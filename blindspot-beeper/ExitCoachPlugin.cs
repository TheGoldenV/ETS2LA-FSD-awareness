using System.Diagnostics;
using System.Numerics;

using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Game.Data;
using ETS2LA.Game.Output;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;
using ETS2LA.State;
using PathLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace BlindSpotBeeper;

/// <summary>
///  Gets you into the lane your route needs well before the junction. Pathfinding only finds out once the junction is on its
///  plan, and then crosses all the lanes in whatever road is left, down to none. This reads the map much further ahead.
/// </summary>
public class ExitCoachPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.exitcoach",
        Name = "Exit Coach",
        Description = "Experimental. With a GPS route set: works out from the map which lane your route needs at the next exit or fork, starts early, and moves you over one " +
                      "lane at a time, asking again when a change is held up. Signal or steer the other way, or switch its signal off twice, and it leaves you alone.",
        Version = "0.1.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private const float ForkMemory = 10f;   // s Pathfinding remembers an indicator for the next fork

    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotBeeper.ExitCoach", Timeout = 0.5f };
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly ExitWay way = new();
    private readonly CrossTraffic.SignalWatch signals = new();
    private ExitAsk ask = new();
    private volatile NavigationData? navigation;
    private NavigationData? listed;                 // the GPS route the set below is of
    private Dictionary<ulong, float> gps = new();
    private int blinkerWas;
    private bool offYours, told;
    private double steeredFor, last;
    private double brokenAt = -100, readAt = -100;

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        ask = new ExitAsk();
        try { Events.Current.Subscribe<NavigationData>(NavigationProvider.Current.EventString, OnNavigation); }
        catch (Exception e) { Logger.Warn($"Exit coach: no GPS route: {e.Message}"); }
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        try { SignalOff(Rig.Blinker(GameTelemetry.Current.GetCurrentData())); } catch { }
        try { Events.Current.Unsubscribe<NavigationData>(NavigationProvider.Current.EventString, OnNavigation); } catch { }
        Quiet();
    }

    private void OnNavigation(NavigationData data) => navigation = data;

    // Nothing to say, nobody held back.
    private void Quiet()
    {
        ExitCoach.Near = false;
        ExitCoach.Wants = 0;
        ExitCoach.Line = "";
        ExitCoach.Ease = 0f;
    }

    protected override void Failing() => Quiet();

    // Ours is still on and nobody will need it: off.
    private void SignalOff(int blinker)
    {
        if (ask.Asked != 0 && blinker == ask.Asked && OutputWatch.SinceStalk > 1) Indicator.Press(channel, ask.Asked);
        ask.Drop();
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) return;
        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { Quiet(); return; }

        double now = clock.Elapsed.TotalSeconds, passed = Math.Clamp(now - last, 0, 0.5);
        last = now;
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        double stalk = OutputWatch.SinceStalk;
        var (given, _) = signals.Step(blinker, stalk, PathfindingLink.Its());
        if (blinker == 0 && blinkerWas != 0) offYours = stalk > 1.5;
        blinkerWas = blinker;

        // Which side you steer to yourself: the keys come as taps, so it has to last.
        float wheel = data.truckFloat.userSteer;
        bool steers = CrossTraffic.YourWheel.Steers(wheel, data.truckFloat.gameSteer, Rig.LaneAssistAsks);
        steeredFor = steers ? steeredFor + passed : Math.Max(0, steeredFor - passed * 0.5);

        PlannedPathData? planned = TurnWatch.Path;
        bool on = ApplicationState.Current.EnableAssists && ApplicationState.Current.DrivingMode != DrivingMode.AdaptiveCruiseControlOnly && planned != null;
        Way? ahead = null;
        PlannedItem? item = null;
        if (on)
        {
            try
            {
                var items = planned!.PlannedPath.ToArray();
                item = items.FirstOrDefault();
                ahead = way.Read(items, rig[0].Origin, Gps());
            }
            catch (Exception e)
            {
                // The path can change under us; anything else is worth one line a minute.
                if (now - brokenAt > 60) Logger.Debug($"Exit coach: could not read the way ahead: {e.Message}");
                brokenAt = now;
            }
        }
        // On a junction, or a moment without a plan: keep what is known, do nothing.
        if (!PlanRepair.Works) on = false;    // asking twice for a lane is only safe with the plan mended in between
        if (!on) { ask.Step(new CoachView(now, false, false, null, speed, 0f, blinker, given, false, 0, 0, false, 0f, false)); Quiet(); if (!ApplicationState.Current.EnableAssists) SignalOff(blinker); return; }

        // Pathfinding takes an indicator within 220 m of a fork as "that exit" where the GPS says nothing, and remembers it a while.
        bool settled = ahead != null && ahead.Open > 220f + speed * ForkMemory;
        Need? need = settled ? ExitMath.Next(ahead!.Legs, ahead.Lane, speed) : null;
        int side = need?.Side ?? 0;
        bool busy = Rig.PassingOpposite || Rig.GuardHolding || Rig.ReturnSide != 0 || Rig.TurnSignal != 0 || Rig.HeldSide != 0 || stalk < 1;
        var cars = side == 0 ? new() : BlindSpotMergePlugin.CarsBeside(rig[0], side).Where(c => c.Along is > -60f and < 60f && c.Speed > 0f).ToList();
        int change = item == null || item.prefabPath != null ? 0 : Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction).Side;

        CoachStep step = ask.Step(new CoachView(now, ahead != null, busy, need, speed, ahead?.Off ?? 0f, blinker, given, offYours,
            steeredFor > 0.5 ? (wheel > 0f ? -1 : 1) : 0, change, side != 0 && Rig.Occupied(rig, speed, side),
            cars.Count == 0 ? 0f : cars.Average(c => c.Speed), Rig.MergeStatus.Length > 0));

        if (step.Press != 0 && OutputWatch.SinceStalk > 1) Indicator.Press(channel, step.Press);
        if (step.TooLate && item != null) PlanRepair.StayInLane(item);
        ExitCoach.Ease = step.Brake;

        if (ahead != null) readAt = now;
        else if (now - readAt > 3) (ExitCoach.Near, ExitCoach.Wants, ExitCoach.Line) = (false, 0, "");
        if (ahead != null)
        {
            ExitCoach.Near = !ask.Alone && (need != null && need.Room < ExitMath.Lead(need.Total + 1, speed) + 300f || ExitMath.NoPassing(ahead.Legs, ahead.Lane, speed));
            ExitCoach.Wants = need != null && !ask.Alone && !step.TooLate && !step.Status.StartsWith("TOO LATE") && need.Room < ExitMath.Lead(need.Total, speed) ? need.Side : 0;
            ExitCoach.Line = step.Status.Length > 0 ? $"Exit coach: {step.Status}" : "";
        }
        if (step.Note != null) Rig.Report($"Exit coach: {step.Note}");
        Announce(need, step);
    }

    // One notice when it starts on a junction, one when it is too late. The rest is in the window.
    private void Announce(Need? need, CoachStep step)
    {
        if (need == null) { told = false; return; }
        bool starts = step.Press != 0 && !told;
        if (!starts && !step.TooLate) return;
        told = true;
        string lanes = need.Lanes == 1 ? "one lane" : $"{need.Lanes} lanes", where = need.Side < 0 ? "left" : "right";
        AudioHandler.Current.Play(DefaultAudio.SoftWarning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.ExitCoach",
            Title = step.TooLate ? "Too late for that lane" : $"Your route needs {lanes} to the {where}",
            Content = step.TooLate ? "Staying in this lane, the route goes on from here" : $"{need.Room:F0} m left. Moving over one at a time",
            CloseAfter = 5,
        });
    }

    private Dictionary<ulong, float> Gps()
    {
        if (navigation is { } now && !ReferenceEquals(now, listed))
        {
            var fresh = new Dictionary<ulong, float>();
            foreach (var e in now.entries ?? []) if (e.nodeUid != 0) fresh[e.nodeUid] = Convert.ToSingle(e.distanceToEnd);
            (listed, gps) = (now, fresh);
        }
        return gps;
    }
}

/// <summary>The road ahead as lanes, and where you are on it.</summary>
/// <param name="Lane">Yours, 0 is the rightmost going your way.</param>
/// <param name="Off">Metres right of the middle of it.</param>
/// <param name="Open">Metres to the first junction with more than one way out where the GPS does not say which.</param>
public sealed record Way(List<Leg> Legs, int Lane, float Off, float Open = float.MaxValue);

/// <summary>
///  Reads the lanes ahead from the game's map: the roads, and through each junction the lane curves that lead to the exit
///  your route takes. That exit comes from Pathfinding's plan, from the GPS nodes beyond it.
/// </summary>
public sealed class ExitWay
{
    private const float Reach = 3000f;      // metres looked ahead
    private const float Fits = 1.8f;        // metres sideways between the end of a lane and the start of the one it goes on as
    private const float Gap = 15f;          // the same along the road: some junction curves start a few metres in

    private sealed record Ends(Vector3[] Start, Vector3[] End, Vector2 Into, Vector2 Out, float Length);   // lanes going your way, from the right; the way they point
    private sealed record Curve(Vector3 Start, Vector3 End, Vector2 Out);

    private readonly Dictionary<(ulong Road, bool Forward), Ends?> roads = new();
    private readonly Dictionary<(ulong Prefab, ulong In, ulong Out), Curve[]> through = new();
    private readonly Dictionary<ulong, ParsedPrefab> prefabs = new();

    /// <param name="items">Pathfinding's plan, the piece you are on first.</param>
    /// <param name="gps">Node on the GPS route, metres left to the destination from there.</param>
    /// <returns>Null on a junction, on the wrong half of the road, or off it.</returns>
    public Way? Read(IReadOnlyList<PlannedItem> items, Vector3 truck, IReadOnlyDictionary<ulong, float> gps)
    {
        if (items.Count == 0 || items[0].prefabPath != null) return null;
        var pieces = items[0].item switch { ParsedRoad one => new List<ParsedRoad> { one }, ParsedRoadList list => list.Roads, _ => new() };
        if (pieces.Count == 0) return null;
        bool forward = (int)items[0].direction == 0;
        var exits = new Dictionary<ulong, ulong>();
        foreach (var i in items)
            if (i.item is ParsedPrefab p && i.endNode != null) exits.TryAdd(p.Prefab.Uid, i.endNode.Uid);
        // The piece of it under the truck.
        Road? under = null;
        float near = 30f;
        foreach (var piece in pieces)
        {
            float t = Math.Clamp(piece.GetFactorForPoint(truck), 0f, 1f);
            float d = Flat(piece.Road.InterpolateCurve(t).Position, truck);
            if (d < near) (near, under) = (d, piece.Road);
        }
        return under == null ? null : Read(under, forward, truck, exits, gps);
    }

    /// <param name="forward">Travelling from the road's first node to its second.</param>
    /// <param name="exits">For junctions on the plan, the node you leave them by.</param>
    public Way? Read(Road under, bool forward, Vector3 truck, IReadOnlyDictionary<ulong, ulong> exits, IReadOnlyDictionary<ulong, float> gps)
    {
        if (roads.Count > 3000) roads.Clear();
        if (through.Count > 1000) { through.Clear(); prefabs.Clear(); }

        ParsedRoad parsed;
        lock (CrossTraffic.FileCaches.Gate) parsed = new ParsedRoad(under);
        float at = Math.Clamp(parsed.GetFactorForPoint(truck), 0f, 1f);
        var here = Lanes(parsed, forward, at);
        if (here == null) return null;
        Vector2 right = Right(parsed, forward, at);
        var off = here.Select(p => Vector2.Dot(new Vector2(truck.X - p.X, truck.Z - p.Z), right)).ToArray();
        int lane = Enumerable.Range(0, off.Length).MinBy(i => MathF.Abs(off[i]));
        if (MathF.Abs(off[lane]) > 2.8f) return null;

        var legs = new List<Leg>();
        MapItem item = under;
        INode node = forward ? under.ForwardNode : under.Node;
        Ends? ends = Of(under, forward);
        if (ends == null) return null;
        float length = ends.Length * (forward ? 1f - at : at), total = length, open = float.MaxValue;
        for (int steps = 0; steps < 120; steps++)
        {
            var next = Other(node, item);
            if (next is Road road && total < Reach)
            {
                bool ahead = road.Node.Uid == node.Uid;
                if (Of(road, ahead) is not { } more) { legs.Add(new Leg(length, ends.End.Length, node.Uid, [])); break; }
                var links = Links(ends.End.Select((p, i) => (i, p)), more);
                if (more.Start.Length == ends.End.Length && links.Count == more.Start.Length && links.All(l => l.From == l.To)) length += more.Length;
                else
                {
                    legs.Add(new Leg(length, ends.End.Length, node.Uid, links));
                    if (links.Count == 0) break;
                    length = more.Length;
                }
                (item, ends, node, total) = (road, more, ahead ? road.ForwardNode : road.Node, total + more.Length);
                continue;
            }
            if (next is not Prefab first || total >= Reach) { legs.Add(new Leg(length, ends.End.Length, node.Uid, [])); break; }

            // Through this junction, and any that follow without a road in between.
            var on = ends.End.Select((p, i) => (From: i, At: p, Out: ends.Out)).ToList();
            MapItem? passed = item;
            Road? beyond = null;
            var crossing = first;
            for (int k = 0; k < 8 && on.Count > 0; k++)
            {
                var by = Exit(crossing, node, on[0].At, exits, gps, out bool settled);
                if (!settled) open = MathF.Min(open, total);
                if (by is not { } outBy) { passed = null; break; }
                var curves = Curves(crossing, node, outBy, on[0].At);
                on = on.SelectMany(o => curves.Where(c => Joins(o.At, c.Start, o.Out)).Select(c => (o.From, At: c.End, c.Out))).DistinctBy(o => (o.From, (int)o.At.X, (int)o.At.Z)).ToList();
                (passed, node) = (crossing, outBy);
                var after = Other(node, crossing);
                if (after is Prefab another) { crossing = another; continue; }
                beyond = after as Road;
                break;
            }
            bool way = beyond?.Node.Uid == node.Uid;
            Ends? onto = passed == null || beyond == null ? null : Of(beyond, way);
            // Not known further on, or the lanes do not fit together: nothing said about it.
            legs.Add(new Leg(length, ends.End.Length, first.Uid, onto == null ? [] : Links(on.Select(o => (o.From, o.At)), onto)));
            if (onto == null || legs[^1].Through.Count == 0) break;
            (item, ends, node, length, total) = (beyond!, onto, way ? beyond!.ForwardNode : beyond!.Node, onto.Length, total + onto.Length);
        }
        return new Way(legs, lane, off[lane], open);
    }

    private static List<(int From, int To)> Links(IEnumerable<(int From, Vector3 At)> on, Ends next) =>
        on.Select(o => (o.From, To: Enumerable.Range(0, next.Start.Length).Where(i => Joins(o.At, next.Start[i], next.Into)).DefaultIfEmpty(-1).MinBy(i => i < 0 ? 0f : Beside(o.At, next.Start[i], next.Into))))
          .Where(l => l.To >= 0).Distinct().ToList();

    private static float Beside(Vector3 a, Vector3 b, Vector2 along) => MathF.Abs((b.X - a.X) * along.Y - (b.Z - a.Z) * along.X);

    private static bool Joins(Vector3 a, Vector3 b, Vector2 along) =>
        Beside(a, b, along) < Fits && MathF.Abs((b.X - a.X) * along.X + (b.Z - a.Z) * along.Y) < Gap;

    private static MapItem? Other(INode node, MapItem from) =>
        node.ForwardItem is { } f && f.Uid != from.Uid ? f as MapItem : node.BackwardItem is { } b && b.Uid != from.Uid ? b as MapItem : null;

    // The node you leave this junction by: on the plan, else on the GPS route, else the only one there is.
    private INode? Exit(Prefab prefab, INode from, Vector3 lane, IReadOnlyDictionary<ulong, ulong> exits, IReadOnlyDictionary<ulong, float> gps, out bool settled)
    {
        var others = prefab.Nodes.Where(n => n.Uid != from.Uid).ToList();
        settled = others.Any(n => gps.ContainsKey(n.Uid));
        var open = settled ? new() : others.Where(n => Curves(prefab, from, n, lane).Length > 0).Take(2).ToList();
        settled |= open.Count == 1;
        if (exits.TryGetValue(prefab.Uid, out ulong planned) && others.FirstOrDefault(n => n.Uid == planned) is { } known) return known;
        float left = gps.TryGetValue(from.Uid, out float l) ? l : float.MaxValue;
        if (others.Where(n => gps.TryGetValue(n.Uid, out float d) && d < left).MaxBy(n => gps[n.Uid]) is { } listed) return listed;
        return open.Count == 1 ? open[0] : null;
    }

    // Lane curves from one node to another. Those only cars may take are left out where there is another. ETS2LA goes by the
    // place it is given for which half of the road you come in on: from the middle of it, it may give the ones of the
    // oncoming half, so it gets the end of one of your lanes.
    private Curve[] Curves(Prefab prefab, INode from, INode to, Vector3 lane)
    {
        var key = (prefab.Uid, from.Uid, to.Uid);
        if (through.TryGetValue(key, out var known)) return known;
        var found = new List<(Curve Curve, bool Cars)>();
        try
        {
            if (!prefabs.TryGetValue(prefab.Uid, out var parsed)) lock (CrossTraffic.FileCaches.Gate) prefabs[prefab.Uid] = parsed = new ParsedPrefab(prefab);
            var (a, b) = parsed.GetPathsFromNodeToNode((Node)from, (Node)to, lane);
            foreach (var path in a.Concat(b))
            {
                // The very end is not always answered.
                Vector3? At(float t, float or) => (path.Interpolate(t, 0f) ?? path.Interpolate(or, 0f))?.Position;
                if (At(0f, 0.01f) is not { } start || At(1f, 0.99f) is not { } end || At(0.95f, 0.9f) is not { } before) continue;
                var go = new Vector2(end.X - before.X, end.Z - before.Z);
                found.Add((new Curve(start, end, go / MathF.Max(go.Length(), 1e-4f)), path.Curves.Any(c => c.AllowedVehicles == AllowedVehicles.SmallVehicles)));
            }
        }
        catch { } // a junction without lane data
        bool trucks = found.Any(f => !f.Cars);
        return through[key] = found.Where(f => !trucks || !f.Cars).Select(f => f.Curve).ToArray();
    }

    private Ends? Of(Road road, bool forward)
    {
        if (roads.TryGetValue((road.Uid, forward), out var known)) return known;
        Ends? ends = null;
        try
        {
            ParsedRoad parsed;
            lock (CrossTraffic.FileCaches.Gate) parsed = new ParsedRoad(road);
            if (Lanes(parsed, forward, forward ? 0f : 1f) is { } start && Lanes(parsed, forward, forward ? 1f : 0f) is { } end) 
                ends = new Ends(start, end, Along(parsed, forward, forward ? 0f : 1f), Along(parsed, forward, forward ? 1f : 0f), road.Length);
        }
        catch { } // a road without lane data
        return roads[(road.Uid, forward)] = ends;
    }

    // Lanes going your way, from the right. ETS2LA lists the ones along the road's own direction as its left side; a one-way
    // road has only right ones, whichever way it is driven (1815 recorded moments against the map).
    private static Vector3[]? Lanes(ParsedRoad road, bool forward, float t)
    {
        Side own = forward != road.Road.LeftHandTraffic ? Side.Left : Side.Right;
        if (road.GetLaneCount(own) == 0) own = own == Side.Left ? Side.Right : Side.Left;
        int count = road.GetLaneCount(own);
        if (count == 0) return null;
        Vector2 right = Right(road, forward, t);
        return Enumerable.Range(0, count).Select(i => road.InterpolateLane(t, own, i, 0f).Position)
            .OrderByDescending(p => p.X * right.X + p.Z * right.Y).ToArray();
    }

    private static Vector2 Right(ParsedRoad road, bool forward, float t) => Along(road, forward, t) is var a ? new Vector2(-a.Y, a.X) : default;

    // Which way you go there.
    private static Vector2 Along(ParsedRoad road, bool forward, float t)
    {
        float from = Math.Clamp(t - 0.02f, 0f, 0.96f);
        Vector3 a = road.Road.InterpolateCurve(from).Position, b = road.Road.InterpolateCurve(from + 0.04f).Position;
        var along = new Vector2(b.X - a.X, b.Z - a.Z) * (forward ? 1f : -1f);
        return along / MathF.Max(along.Length(), 1e-4f);
    }

    private static float Flat(Vector3 a, Vector3 b) => new Vector2(a.X - b.X, a.Z - b.Z).Length();
}
