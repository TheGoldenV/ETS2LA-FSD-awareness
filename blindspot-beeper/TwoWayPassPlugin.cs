using System.Diagnostics;
using System.Numerics;

using ETS2LA.Game.Output;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Shared;
using ETS2LA.State;

using Hexa.NET.ImGui;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Passes slow vehicles on the other direction's lane of a plain two-way road, one lane each
///  way with nothing between them. It moves Pathfinding's path across and back (ETS2LA steers)
///  and works the throttle itself while out there, since cruise control would brake for the
///  oncoming traffic now on the path. Divided roads and motorways never qualify.
/// </summary>
public class TwoWayPassPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.twowaypass",
        Name = "Two-Way Overtake",
        Description = "Experimental. With assists on, passes slow vehicles using the oncoming lane on two-way roads with one lane each way, when the road ahead is clear far enough. Moves Pathfinding's path, so ETS2LA steers. Never on divided roads or motorways. Right-hand traffic only.",
        Version = "0.1.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private enum State { Watching, Out, Back, Abort, Resting }

    private const float Accel = 0.4f;        // m/s², a loaded truck; checked again every tick
    private const float ReturnRoom = 15f;    // metres clear ahead of the one you passed before cutting back
    private const float StraightEnough = 0.2f; // most heading change over any 60 m (radius about 300 m)

    private static readonly Vector4 White = new(0.9f, 0.9f, 0.9f, 1f);
    private static readonly Vector4 Green = new(0.3f, 0.95f, 0.45f, 1f);
    private static readonly Vector4 Amber = new(1f, 0.75f, 0.2f, 1f);
    private static readonly Vector4 Red = new(1f, 0.35f, 0.3f, 1f);
    private static readonly Vector4 Grey = new(0.6f, 0.6f, 0.6f, 1f);

    private sealed record Panel(string Headline, Vector4 Color, string[] Lines);
    private volatile Panel? panel;
    private volatile string lastAction = "";
    private readonly Stopwatch sinceAction = new();

    private readonly WindowDefinition window = new()
    {
        Title = "Two-Way Overtake",
        Width = 360,
        Height = 250,
        X = 670,
        Y = 500,
        Alpha = 0.85f,
    };

    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotBeeper.TwoWayPass", Timeout = 0.5f };
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly TwoWayMath.Horizon horizon = new();
    private readonly Dictionary<int, double> lastSeen = new(); // vehicle id: when last listed
    private int learnt, savedLearnt;
    private double firstData = -1;

    private State state = State.Watching;
    private double since, readySince = -1;
    private PathShift? shift;
    private int passing = -1;
    private float top;
    private bool pedal;       // we sent throttle or brake last tick
    private double pressedAt = -10, offSince = -1, settledAt = -1;
    private int rebuilt;
    private float reported;

    // Learnt once and kept: it was starting again from 0/8 after every restart.
    private static readonly string HorizonFile = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "ETS2LA", "thegoldenv.twoway-horizon.json");
    private int savedCount;

    private void LoadHorizon()
    {
        try
        {
            if (horizon.Count == 0 && File.Exists(HorizonFile))
                horizon.Load(System.Text.Json.JsonSerializer.Deserialize<float[]>(File.ReadAllText(HorizonFile)) ?? Array.Empty<float>());
        }
        catch { } // a bad file: learn again
        savedCount = horizon.Count;
    }

    private void SaveHorizon()
    {
        try { File.WriteAllText(HorizonFile, System.Text.Json.JsonSerializer.Serialize(horizon.Sightings)); }
        catch { }
        savedCount = horizon.Count;
    }

    public override void OnEnable()
    {
        LoadHorizon();
        GameTelemetry.Current.ReadTrailerData = true;
        OverlayHandler.Current.RegisterWindow(window, Render);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        SaveHorizon();
        Stop();
        state = State.Watching;
        panel = null;
        OverlayHandler.Current.UnregisterWindow(window);
    }

    // Everything back as Pathfinding had it.
    private void Stop()
    {
        shift?.Restore();
        shift = null;
        Rig.PassingOpposite = false;
        if (pedal) Pedal.Release(channel);
        pedal = false;
        readySince = -1;
    }

    private void Show(string headline, Vector4 color, params string[] lines) => panel = new Panel(headline, color, lines);

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) { Stop(); state = State.Watching; panel = null; return; }
        if (data.paused) return;

        double now = clock.Elapsed.TotalSeconds;
        List<Unit> rig = Rig.Read(data);
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        PlannedPathData? planned = TurnWatch.Path;
        float speed = Rig.Speed(data);
        if (rig.Count > 0 && traffic != null) Learn(rig[0], traffic, planned, now);

        bool out_ = state is State.Out or State.Back or State.Abort;
        if (!ApplicationState.Current.EnableAssists || rig.Count == 0 || traffic == null)
        {
            // Nobody is steering by the path now: put it back at once.
            if (out_) Say("Two-way overtake dropped: assists off. You are steering");
            Stop();
            state = State.Watching;
            Show("OFF: assists are not engaged", Grey);
            return;
        }

        Unit truck = rig[0];
        bool pathOk = planned != null && Follow(planned, truck);
        if (out_ && !pathOk)
        {
            Say("Two-way overtake dropped: lost the path. Check your lane");
            Stop();
            state = State.Watching;
            return;
        }

        switch (state)
        {
            case State.Resting:
                double left = 10 - (now - since);
                if (left <= 0) state = State.Watching;
                Show($"RESTING {Math.Max(left, 0):F0} s", Grey);
                return;
            case State.Watching:
                Watch(data, rig, traffic, planned, now, speed);
                return;
            default:
                Drive(data, rig, traffic, planned!, now, speed);
                return;
        }
    }

    // Your own lane as the map has it, from 20 m behind you on along the route. A point's
    // Along minus Zero is metres ahead of the truck.
    private sealed record LaneLine(List<Vector3> Points, float Zero, float Reach);

    private static LaneLine Lane(PathShift road, PlannedPathData planned, Unit truck, float at, float reach)
    {
        var (points, start) = road.HomeLane(at - 20f);
        float zero = MathF.Min(20f, at) - start;
        // Past the end of this road piece the route is not moved, so follow Pathfinding's own path.
        float end = road.Length - at;
        if (end < reach)
        {
            try
            {
                float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength;
                for (float d = end + 8f; d <= reach && here + d <= planned.TotalLength; d += 8f)
                    if (planned.InterpolateDist(here + d, affectLaneChange: false) is { } p) points.Add(p.Position);
            }
            catch { } // the path can change under us; less reach is the safe side
        }
        float length = 0f;
        for (int i = 0; i < points.Count - 1; i++) length += Vector3.Distance(points[i], points[i + 1]);
        return new LaneLine(points, zero, length - zero);
    }

    // Keeps our copy on the item you are on, if Pathfinding rebuilt its path meanwhile.
    private bool Follow(PlannedPathData planned, Unit truck)
    {
        if (shift == null) return true;
        var items = planned.PlannedPath.ToArray();
        if (items.Any(i => ReferenceEquals(i, shift.Item))) return true;
        // A new item: same road, map's own lanes. Read where you are across and carry on from there.
        PlannedItem? item = items.FirstOrDefault();
        PathShift? fresh = item == null ? null : PathShift.Read(item);
        if (fresh == null) return false;
        float at = fresh.Along(truck.Origin);
        var line = Lane(fresh, planned, truck, at, 30f);
        if (Geometry.Locate(line.Points, truck.Origin) is not { } spot) return false;
        float across = Math.Clamp(-spot.Side / fresh.Width, 0f, 1f);
        shift = fresh;
        rebuilt++;
        Rig.Report($"Two-way overtake: path was rebuilt ({rebuilt} so far), carried on at {across:P0} across");
        shift.Step(at, across, 50f, 0.01f, across);
        return true;
    }

    // What a pass from here takes, and how far ahead you must be able to see for what you cannot
    // see yet. Before you draw level you can still drop back, so that only has to cover the rest of
    // the pass from the moment you would draw level, or else pulling back in.
    private static (float Seconds, float Metres, float Unseen)? Needs(float speed, float toLevel, float past,
                                                                    float theirs, float top, float width, float worst)
    {
        float across = TwoWayMath.Across(width);
        if (TwoWayMath.Plan(toLevel + past, speed, theirs, top, Accel) is not { } whole) return null;
        float atLevel = speed;
        if (toLevel > 0f && TwoWayMath.Plan(toLevel, speed, theirs, top, Accel) is { } approach)
            atLevel = MathF.Min(top, speed + Accel * approach.Seconds);
        if (TwoWayMath.Plan(past, atLevel, theirs, top, Accel) is not { } rest) return null;
        float commit = TwoWayMath.Needed(rest.Seconds + across, rest.Metres + across * top, worst);
        float bail = (worst + speed) * (across + TwoWayMath.Margin);
        return (whole.Seconds + across, whole.Metres + across * top, toLevel > 0f ? MathF.Max(commit, bail) : commit);
    }

    private void Watch(GameTelemetryData data, List<Unit> rig, TrafficData traffic, PlannedPathData? planned,
                       double now, float speed)
    {
        Unit truck = rig[0];
        float rigLength = Geometry.RigLength(rig);
        float wanted = ApplicationState.Current.DesiredSpeed;
        float limit = data.truckFloat.speedLimit;
        float? seen = horizon.Value(Farthest(truck, traffic));
        string range = seen is float h ? $"Traffic shows from about {h:F0} m ahead" : $"Learning how far traffic shows ({horizon.Count}/8)";

        string? off = planned == null ? "no route (is Pathfinding on?)"
                    : Rig.TurnSignal != 0 ? "turn coming up"
                    : Rig.ReturnSide != 0 || Rig.GuardHolding ? "another lane change going on"
                    : speed < 40f / 3.6f ? "below 40 km/h"
                    : !PathfindingLink.Ready() ? "Pathfinding indicators are off"
                    : null;
        if (off != null) { readySince = -1; Show($"OFF: {off}", Grey, range); return; }

        PlannedItem? item = planned!.PlannedPath.FirstOrDefault();
        PathShift? road = item == null ? null : PathShift.Read(item);
        if (road == null) { readySince = -1; Show("NO: junction or odd lanes here", White, range); return; }
        float at = road.Along(truck.Origin);
        if (road.Unsuitable(at, at + 1f) is { } why) { readySince = -1; Show($"NO: {why}", White, range); return; }

        var line = Lane(road, planned, truck, at, TwoWayMath.Horizon.Most);
        var others = Sort(truck, traffic, line, road.Width);

        // The first vehicle ahead in your lane, close enough to be holding you up.
        var slow = others.Where(t => t.Home && t.Along > truck.Front - 1f).MinBy(t => t.Along);
        float gap = slow == null ? float.MaxValue : slow.Along - slow.Length / 2 - truck.Front;
        if (slow == null || gap > MathF.Max(60f, speed * 2.5f))
        {
            readySince = -1;
            Show("NO NEED: nothing slow close ahead", White, range);
            return;
        }
        string ahead = $"Ahead: {slow.Speed * 3.6f:F0} km/h, {gap:F0} m";
        top = MathF.Min(wanted, limit > 1f ? limit + 10f / 3.6f : wanted);
        if (slow.Speed > top - 12f / 3.6f || slow.Speed < 3f)
        {
            readySince = -1;
            Show(slow.Speed < 3f ? "NO: it is stopped" : "NO NEED: not slow enough to pass", White, ahead, range);
            return;
        }

        var unmet = new List<string>();
        float worst = MathF.Max(limit * 1.2f, 25f);
        var needs = Needs(speed, MathF.Max(gap, 0f), slow.Length + rigLength + ReturnRoom, slow.Speed, top, road.Width, worst);
        string sight = "";
        if (needs is not { } n) unmet.Add("cannot get past quickly enough");
        else
        {
            sight = $"Can see {seen ?? 0:F0} m, need {n.Unseen:F0} m";
            if (road.Unsuitable(at, at + n.Metres + 40f) is { } bad) unmet.Add(bad);
            if (!Straight(line, n.Metres + 40f)) unmet.Add("road bends too much ahead");
            if (seen is not float sees) unmet.Add("still learning how far traffic shows");
            else
            {
                if (sees < n.Unseen) unmet.Add($"can see {sees:F0} m, need {n.Unseen:F0} m");
                if (line.Reach < MathF.Min(sees, n.Metres + worst * (n.Seconds + TwoWayMath.Margin)) - 10f)
                    unmet.Add("cannot follow the road far enough ahead");
            }
            if (Oncoming(truck, others, n.Seconds, n.Metres, TwoWayMath.Margin) is { } coming) unmet.Add(coming);
        }
        float slowFront = slow.Along + slow.Length / 2;
        if (others.Any(t => t.Home && t.Id != slow.Id && t.Along - t.Length / 2 > slowFront - 1f
                            && t.Along - t.Length / 2 < slowFront + rigLength + ReturnRoom + 10f))
            unmet.Add("no room to pull back in ahead of it");
        if (Rig.Occupied(rig, speed, -1)) unmet.Add("something beside or coming up on your left");
        if (Rig.Blinker(data) != 0) unmet.Add("your indicator is on");
        if (data.truckFloat.userBrake > 0.1f) unmet.Add("you are braking");

        if (unmet.Count > 0)
        {
            readySince = -1;
            Show("CONDITIONS NOT MET", Amber, unmet.Select(u => $"- {u}").Prepend(ahead).Append(range).ToArray());
            return;
        }

        if (readySince < 0) readySince = now;
        if (now - readySince < 2)
        {
            Show("CLEAR, about to pull out", Green, ahead, $"Pass: {needs!.Value.Seconds:F0} s, {needs.Value.Metres:F0} m", sight);
            return;
        }

        shift = road;
        passing = slow.Id;
        state = State.Out;
        since = now;
        offSince = -1;
        Rig.PassingOpposite = true;
        if (PathfindingLink.Hold()) Press(-1, now);
        Say($"Pulling out to pass a {slow.Speed * 3.6f:F0} km/h vehicle: {needs!.Value.Seconds:F0} s, {needs.Value.Metres:F0} m. {sight}");
    }

    private void Drive(GameTelemetryData data, List<Unit> rig, TrafficData traffic, PlannedPathData planned,
                       double now, float speed)
    {
        PathfindingLink.Hold();
        Unit truck = rig[0];
        PathShift road = shift!;
        float at = road.Along(truck.Origin);
        float front = truck.Front, rear = front - Geometry.RigLength(rig);
        float most = TwoWayMath.Sideways / MathF.Max(speed, 8f) / road.Width;
        float path = road.At(at);
        int blinker = Rig.Blinker(data);
        var line = Lane(road, planned, truck, at, TwoWayMath.Horizon.Most);
        var others = Sort(truck, traffic, line, road.Width);
        var slow = others.FirstOrDefault(t => t.Id == passing);
        bool userBrakes = data.truckFloat.userBrake > 0.3f;
        // Where the truck really is across, not just where the path is.
        float real = Geometry.Locate(line.Points, truck.Origin) is { } me ? Math.Clamp(-me.Side / road.Width, -0.5f, 1.5f) : path;

        // Where you stand against the one you are passing.
        float theirRear = slow == null ? float.MinValue : slow.Along - slow.Length / 2;
        float theirFront = slow == null ? float.MinValue : slow.Along + slow.Length / 2;
        bool level = slow != null && front > theirRear - 2f && rear < theirFront;
        bool clear = slow == null || rear > theirFront + ReturnRoom;

        if (state == State.Out)
        {
            float theirs = slow?.Speed ?? 0f;
            float worst = MathF.Max(data.truckFloat.speedLimit * 1.2f, 25f);
            float toLevel = slow == null ? 0f : MathF.Max(theirRear - front, 0f);
            float past = slow == null ? 0f : MathF.Max(theirFront + ReturnRoom - MathF.Max(rear, theirRear - (front - rear)), 0f);
            var needs = Needs(speed, toLevel, past, theirs, top, road.Width, worst) ?? (60f, speed * 60f, float.MaxValue);

            if (MathF.Abs(real - path) * road.Width > 1.2f) { if (offSince < 0) offSince = now; }
            else offSince = -1;

            string? trouble = Oncoming(truck, others, needs.Seconds, needs.Metres, level ? 1f : TwoWayMath.Margin)
                              ?? road.Unsuitable(at, at + needs.Metres + 20f)
                              ?? (now - since > 45 ? "taking too long" : null)
                              ?? (userBrakes ? "you braked" : null)
                              ?? (offSince >= 0 && now - offSince > 1.5 ? "the truck is not following the path" : null);
            // Not level yet: what you cannot see must still leave time to finish from level, or to pull back.
            if (!level && horizon.Value(Farthest(truck, traffic)) is float sees && sees < needs.Unseen)
                trouble ??= $"can see {sees:F0} m, need {needs.Unseen:F0} m";

            if (trouble != null && level && !userBrakes)
            {
                // Beside it: finishing may be quicker than dropping back.
                float drop = TwoWayMath.DropBack(front - theirRear + 3f, speed, theirs);
                if (needs.Seconds < drop) trouble = null;
            }

            if (trouble != null)
            {
                state = State.Abort;
                since = now;
                Say($"Pulling back in: {trouble}");
                if (blinker == -1) Press(-1, now);
            }
            else if (clear && real > 0.85f)
            {
                state = State.Back;
                since = now;
                if (blinker == -1) Indicator.Press(channel, -1);
                Press(1, now);
                Say("Passed, moving back in");
            }
            else
            {
                if (real >= 0.85f && blinker == -1 && now - since > 3) Press(-1, now);
                road.Step(at, 1f, speed * 4f, most);
                Pedal.Drive(channel, Math.Clamp((top - speed) * 0.5f + 0.3f, 0f, 1f));
                pedal = true;
                Show("PASSING on the other lane", Green,
                     slow == null ? "Lost sight of the slow one" : level ? "Beside it" : $"{MathF.Max(theirRear - front, 0f):F0} m to its back",
                     $"Clear needed: {needs.Seconds:F0} s, {needs.Metres:F0} m",
                     $"Across: path {path:P0}, truck {real:P0}",
                     $"Speed {speed * 3.6f:F0}, aiming {top * 3.6f:F0} km/h");
                return;
            }
        }

        if (state == State.Abort)
        {
            // Never move back across while you are beside it: drop behind first.
            bool behind = slow == null || front < theirRear - 3f;
            if (behind || clear) road.Step(at, 0f, speed * 3f, most * 1.5f);
            else road.Step(at, path, speed * 3f, most); // hold where you are
            if (!clear && !behind || (behind && slow != null && speed > slow.Speed && front > theirRear - 25f))
            {
                Pedal.Brake(channel, level ? 0.6f : 0.3f, data);
                pedal = true;
            }
            else if (pedal) { Pedal.Release(channel); pedal = false; }
            Show("PULLING BACK IN", Red, behind ? "Moving back behind it" : clear ? "Moving back in ahead of it" : "Dropping back behind it",
                 $"Across: path {path:P0}, truck {real:P0}");
        }
        else // Back
        {
            if (blinker == 0 && now - since < 4) Press(1, now); // in case the first press was skipped
            road.Step(at, 0f, speed * 4f, most);
            if (pedal) { Pedal.Release(channel); pedal = false; }
            Show("MOVING BACK in", Green, $"Across: path {path:P0}, truck {real:P0}");
        }

        bool settled = road.Settled(at);
        if (settled && settledAt < 0) settledAt = now;
        if (!settled) settledAt = -1;
        bool home = real < 0.12f;
        if (settled && (home || now - settledAt > 15))
        {
            if (Rig.Blinker(data) != 0) Press(Rig.Blinker(data), now);
            Say(!home ? "Path is back in your lane, but the truck is not: check it"
                : state == State.Back ? "Back in your lane" : "Back in your lane, pass dropped");
            Stop();
            state = State.Resting;
            since = now;
        }
    }

    // The game shows a press a moment later: never press twice before it has.
    private void Press(int side, double now)
    {
        if (now - pressedAt < 1.5) return;
        Indicator.Press(channel, side);
        pressedAt = now;
    }

    private sealed record Other(int Id, float Along, float Side, float Speed, float Length, int Way, bool Home, bool Opposite);

    // Every vehicle near your road, placed against your own lane as the map has it.
    private static List<Other> Sort(Unit truck, TrafficData traffic, LaneLine lane, float width)
    {
        var list = new List<Other>();
        foreach (var v in traffic.vehicles)
        {
            if (v.Position == Vector3.Zero || MathF.Abs(v.Position.Y - truck.Origin.Y) > 8f) continue;
            if (Geometry.Locate(lane.Points, v.Position) is not { } spot) continue;
            float side = spot.Side;
            bool home = MathF.Abs(side) < 2f;
            bool opposite = MathF.Abs(side + width) < 2.4f;
            if (!home && !opposite) continue;
            list.Add(new Other(v.id, spot.Along - lane.Zero, side, v.speed, v.Size.Z, Rig.Way(v.id, truck), home, opposite));
        }
        return list;
    }

    // The first thing in the other lane that would meet you before you are back, or null.
    private static string? Oncoming(Unit truck, List<Other> others, float seconds, float metres, float margin)
    {
        foreach (var o in others.Where(o => o.Opposite && o.Along > truck.Front - 30f).OrderBy(o => o.Along))
        {
            float distance = o.Along - truck.Front;
            if (o.Way == 1) return distance < metres + 50f ? $"vehicle in the other lane going your way, {distance:F0} m" : null;
            float theirs = o.Way == -1 || o.Speed > 1f ? o.Speed : 0f;
            if (distance - theirs * (seconds + margin) < metres + 20f)
                return theirs < 1f ? $"something standing in the other lane, {distance:F0} m" : $"oncoming {distance:F0} m away";
        }
        return null;
    }

    // The farthest vehicle listed, when the list is full: anything beyond may be left out.
    private static float? Farthest(Unit truck, TrafficData traffic)
    {
        var listed = traffic.vehicles.Where(v => v.Position != Vector3.Zero).ToArray();
        if (listed.Length < 38) return null;
        return listed.Max(v => Vector3.Distance(v.Position, truck.Origin));
    }

    // Only vehicles turning up on your own road ahead count: ones appearing beside you or on
    // side roads say nothing about how far up the road you can see.
    private void Learn(Unit truck, TrafficData traffic, PlannedPathData? planned, double now)
    {
        if (firstData < 0) firstData = now;
        bool settled = now - firstData > 5;
        // New to the list now. The game reuses vehicle ids, so an id gone for 3 s is a new vehicle.
        var fresh = traffic.vehicles.Where(v => v.Position != Vector3.Zero
                                                && !(lastSeen.TryGetValue(v.id, out double was) && now - was < 3)).ToList();
        foreach (var v in traffic.vehicles) if (v.Position != Vector3.Zero) lastSeen[v.id] = now;
        if (lastSeen.Count > 500)
            foreach (var id in lastSeen.Where(kv => now - kv.Value > 10).Select(kv => kv.Key).ToList()) lastSeen.Remove(id);
        if (fresh.Count == 0 || !settled || planned == null) return;
        var route = new List<Vector3>();
        try
        {
            float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength;
            for (float d = 0f; d <= TwoWayMath.Horizon.Most && here + d <= planned.TotalLength; d += 10f)
                if (planned.InterpolateDist(here + d, affectLaneChange: false) is { } p) route.Add(p.Position);
        }
        catch { return; }
        foreach (var v in fresh)
            if (Geometry.OnRoute(route, v.Position) is { Off: < 9f } spot && spot.Along > 60f)
            {
                horizon.Add(spot.Along);
                learnt++;
            }
        if (learnt - savedLearnt >= 10) { SaveHorizon(); savedLearnt = learnt; }
        // Into the log now and then, so a drive shows what the game gives us.
        if (horizon.Value() is float h && MathF.Abs(h - reported) > 50f)
        {
            reported = h;
            Rig.Report($"Two-way overtake: traffic shows from about {h:F0} m ahead ({horizon.Count} sightings)");
        }
    }

    // No sharper than about a 300 m radius over the stretch you need.
    private static bool Straight(LaneLine line, float metres)
    {
        var lane = line.Points;
        var headings = new List<(float At, float Angle)>();
        float run = 0f;
        for (int i = 0; i < lane.Count - 1 && run < metres; i++)
        {
            Vector3 d = lane[i + 1] - lane[i];
            float length = MathF.Sqrt(d.X * d.X + d.Z * d.Z);
            if (length < 0.5f) continue;
            headings.Add((run, MathF.Atan2(d.X, d.Z)));
            run += length;
        }
        for (int i = 0; i < headings.Count; i++)
            for (int j = i + 1; j < headings.Count && headings[j].At - headings[i].At <= 60f; j++)
            {
                float turn = MathF.Abs(MathF.IEEERemainder(headings[j].Angle - headings[i].Angle, MathF.Tau));
                if (turn > StraightEnough) return false;
            }
        return true;
    }

    private void Say(string why)
    {
        lastAction = why;
        sinceAction.Restart();
        Rig.Report($"Two-way overtake: {why}");
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.TwoWay",
            Title = "Two-way overtake",
            Content = why,
            CloseAfter = 3,
        });
    }

    private void Render()
    {
        Panel? current = panel;
        if (current == null)
        {
            ImGui.Text("Waiting for the game...");
            return;
        }
        ImGui.TextColored(current.Color, current.Headline);
        ImGui.Separator();
        foreach (string line in current.Lines)
            if (line.Length > 0) ImGui.Text(line);
        if (lastAction.Length > 0)
        {
            ImGui.Separator();
            ImGui.TextWrapped($"Last: {lastAction} ({sinceAction.Elapsed.TotalSeconds:F0} s ago)");
        }
    }
}
