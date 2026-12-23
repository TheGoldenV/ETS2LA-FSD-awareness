using System.Diagnostics;
using System.Numerics;

using ETS2LA.Game.Output;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Shared;
using ETS2LA.State;

using Hexa.NET.ImGui;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  On roads with two or more lanes your way: indicates left to pass a slower vehicle, then
///  looks for a gap on the right, has the merge helper hold you beside it and indicates back.
///  Pathfinding does the steering, cruise control the speed.
/// </summary>
public class AutoOvertakePlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.autoovertake",
        Name = "Auto Overtake",
        Description = "Experimental. With assists on and two lanes your way, passes slower vehicles by indicating left, then moves back right. Needs Pathfinding; the Merge Helper finds and holds the gap back. Right-hand traffic only.",
        Version = "0.3.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private enum State { Watching, Passing, Returning, Back, Resting }

    private const float ClearToStart = 500f; // metres without a junction or turn before going out
    private const float NeededWithin = 350f; // closer than this and you want to be on the right again

    private static readonly Vector4 White = new(0.9f, 0.9f, 0.9f, 1f);
    private static readonly Vector4 Green = new(0.3f, 0.95f, 0.45f, 1f);
    private static readonly Vector4 Amber = new(1f, 0.75f, 0.2f, 1f);
    private static readonly Vector4 Grey = new(0.6f, 0.6f, 0.6f, 1f);

    // Built on the tick thread, drawn on the overlay thread.
    private sealed record Panel(string Headline, Vector4 Color, string[] Lines);
    private volatile Panel? panel;
    private volatile string lastAction = "";
    private readonly Stopwatch sinceAction = new();

    private readonly WindowDefinition window = new()
    {
        Title = "Auto Overtake",
        Width = 340,
        Height = 260,
        X = 670,
        Y = 220,
        Alpha = 0.85f,
    };

    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotBeeper.AutoOvertake", Timeout = 0.5f };
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private State state = State.Watching;
    private double since, slowSince = -1, openSince = -1, pressedAt = -1;
    private int pressed, passing = -1;
    private float yours;      // the pace you wanted when you pulled out
    private bool leftBefore;  // was there a lane on your left when you started back
    private double returnAt;  // when you first wanted back

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        Reset();
        pressedAt = -1;
        lastAction = "";
        OverlayHandler.Current.RegisterWindow(window, Render);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Reset();
        panel = null;
        Rig.OvertakeLine = "";
        OverlayHandler.Current.UnregisterWindow(window);
    }

    // Forget the manoeuvre, and let the merge helper give the cruise speed back.
    private void Reset()
    {
        state = State.Watching;
        slowSince = openSince = -1;
        Rig.ReturnSide = 0;
        Rig.PassGap = null;
    }

    private void Show(string headline, Vector4 color, params string[] lines)
    {
        panel = new Panel(headline, color, lines);
        Rig.OvertakeLine = headline;
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) { Reset(); panel = null; Rig.OvertakeLine = ""; return; }
        if (data.paused) return;

        List<Unit> rig = Rig.Read(data);
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        double now = clock.Elapsed.TotalSeconds;
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        PlannedPathData? planned = TurnWatch.Path;

        // Switch our indicator off if the lane change did not. Not while Lane Change Guard is
        // holding it: that would let it go later with no indicator.
        if (pressedAt >= 0 && Rig.GuardHolding) pressedAt = now;
        if (pressedAt >= 0 && now - pressedAt > 15)
        {
            if (blinker == pressed) Indicator.Press(channel, pressed);
            pressedAt = -1;
        }

        bool manoeuvring = state is State.Passing or State.Returning or State.Back;
        float floor = manoeuvring ? 30f : 50f; // dropping back to a gap must not end the overtake
        string? off = !ApplicationState.Current.EnableAssists ? "assists are not engaged"
                    : rig.Count == 0 || traffic == null ? "no game data yet"
                    : planned == null ? "no route (is Pathfinding on?)"
                    : Rig.TurnSignal != 0 ? "turn coming up"
                    : speed < floor / 3.6f ? $"below {floor:F0} km/h"
                    : null;
        if (off != null)
        {
            if (state is State.Passing or State.Returning) Say($"Overtake dropped, {off}. Check your lane");
            Reset();
            Show($"OFF: {off}", Grey);
            return;
        }

        Unit truck = rig[0];
        float front = truck.Front, rear = front - Geometry.RigLength(rig);
        bool? leftLane = TurnWatch.LaneBeside(planned!, truck, -1);
        bool? rightLane = TurnWatch.LaneBeside(planned!, truck, 1);
        string lanes = leftLane == true ? "Lanes: double lane, one to your left"
                     : rightLane == true ? "Lanes: double lane, one to your right"
                     : leftLane == null ? "Lanes: junction or ramp, cannot tell"
                     : "Lanes: only one your way";
        string mine = $"Speed: {speed * 3.6f:F0} km/h (cruise {ApplicationState.Current.DesiredSpeed * 3.6f:F0}, " +
                      $"limit {data.truckFloat.speedLimit * 3.6f:F0})";

        switch (state)
        {
            case State.Resting:
                double left = 15 - (now - since);
                if (left <= 0) state = State.Watching;
                Show($"RESTING {Math.Max(left, 0):F0} s", Grey, lanes, mine);
                return;

            case State.Watching:
                Watch(data, rig, traffic!, planned!, now, speed, blinker, leftLane, lanes, mine);
                return;
        }

        List<LaneCar> cars = BlindSpotMergePlugin.CarsBeside(truck, 1);
        string? needed = Needed(planned!, truck);

        if (state == State.Passing)
        {
            // The indicator going right means you, or the route, are already moving back.
            if (blinker == 1 && now - since > 1) { returnAt = now; MovingBack(now, leftLane); return; }
            // No lane to the right and no indicator: the change never happened, or you are back.
            if (blinker == 0 && now - since > 6 && rightLane == false) { Finish(now, "Already in the right lane"); return; }
            if (blinker == -1)
            {
                Show("CHANGING LANES left", Amber, lanes, mine);
                return;
            }

            var ahead = traffic!.vehicles.FirstOrDefault(v => v.id == passing && v.Position != Vector3.Zero);
            float along = ahead == null ? 0f : truck.ToLocal(ahead.Position).Along;
            bool past = ahead == null || along + ahead.Size.Z / 2 <= rear - 8f;
            // Slower than you are going, not than your set speed: at a high cruise everyone is that.
            bool another = cars.Any(c => c.Speed >= 5f && c.Speed <= MathF.Min(yours, speed) - 8f / 3.6f
                                         && c.Along - c.Length / 2 > front && c.Along - c.Length / 2 < front + MathF.Max(120f, speed * 4f));

            if (needed != null || (past && !another && now - since > 6) || now - since > 60)
            {
                state = State.Returning;
                since = returnAt = now;
                openSince = -1;
                Rig.PassGap = null;
                Rig.ReturnSide = 1;
                Say(needed != null ? $"Need to go back: {needed}" : "Looking for a gap to move back");
                return;
            }

            // Where you expect to come back in: just ahead of the one you are passing.
            Rig.PassGap = null;
            if (!past)
            {
                float length = front - rear;
                var (middle, size) = MergePlanner.Between(along + ahead!.Size.Z / 2 + length / 2 + 10f, length, cars);
                Rig.PassGap = new Gap(1, middle, size, false);
            }
            Show("PASSING", Green,
                 past ? (another ? "Another slow one ahead, staying out" : "Past it")
                      : $"Vehicle on your right, {MathF.Max(along + ahead!.Size.Z / 2 - rear, 0f):F0} m left to clear",
                 past ? "" : "Marked in Blind Spot: where to come back",
                 mine);
            return;
        }

        if (state == State.Returning)
        {
            if (blinker == 1) { MovingBack(now, leftLane); return; }
            if (blinker == -1) // you want to stay out
            {
                Rig.ReturnSide = 0;
                state = State.Passing;
                since = now;
                return;
            }
            if (rightLane == false && now - since > 3) { Finish(now, "Already in the right lane"); return; }
            if (now - returnAt > 90) { Finish(now, "No gap found, move back yourself"); return; }

            // The same rules Lane Change Guard goes by, so it has no reason to hold what we signal.
            bool fits = MergePlanner.Fits(front, rear, speed, cars) && !MergePlanner.Ahead(front, speed, cars)
                        && !Rig.Occupied(rig, speed, 1);
            if (!fits || rightLane != true) openSince = -1;
            else if (openSince < 0) openSince = now;
            bool roadOk = RoadEnough(planned!, truck, MathF.Max(60f, speed * 3f));

            if (openSince >= 0 && now - openSince >= 1 && roadOk)
            {
                Signal(1, now, "Preparing to change lanes: moving back right");
                MovingBack(now, leftLane);
                return;
            }

            string headline = fits ? "HOLDING beside the gap"
                            : Rig.Gap is { Side: 1 } ? "LINING UP with a gap on the right"
                            : "LOOKING for a gap on the right";
            Show(headline, Amber,
                 needed != null ? $"Needed: {needed}" : "Past the slower vehicle",
                 Rig.Gap is { Side: 1 } gap ? $"Gap: {(gap.Open ? "beside you" : gap.Middle > (front + rear) / 2 ? "ahead of you" : "behind you")}"
                                            : "Gap: none in sight yet",
                 rightLane == null ? "Waiting: junction or ramp"
                     : !fits ? "Waiting: right lane not free"
                     : !roadOk ? "Waiting: road piece ends too soon"
                     : "Gap holds, signalling in a moment",
                 mine);
            return;
        }

        // State.Back: signalled, waiting for the change to finish and the indicator to stop.
        if (now - since > 2 && blinker != 1)
        {
            // Go by the road, not the indicator: it also goes off when a change is dropped.
            if (rightLane == false || (leftLane == true && !leftBefore)) { Finish(now, "Back in the right lane"); return; }
            if (rightLane == null)
            {
                if (now - since > 15) Finish(now, "Cannot tell which lane you are in, check it");
                return;
            }
            state = State.Returning;
            since = now;
            openSince = -1;
            Say("Lane change did not happen, trying again");
            return;
        }
        Show("MOVING BACK right", Green, lanes, mine);
    }

    private void Watch(GameTelemetryData data, List<Unit> rig, TrafficData traffic, PlannedPathData planned,
                       double now, float speed, int blinker, bool? leftLane, string lanes, string mine)
    {
        Unit truck = rig[0];
        float front = truck.Front, rear = front - Geometry.RigLength(rig);

        // Held up means slower than the cruise speed you set, whatever the limit says.
        float wanted = ApplicationState.Current.DesiredSpeed;
        float look = Geometry.LookAhead(speed);
        List<Vector3> route = RouteAhead(planned, truck.Origin, front + look);

        TrafficVehicle? slow = null;
        float distance = float.MaxValue;
        foreach (var v in traffic.vehicles)
        {
            if (v.Position == Vector3.Zero || Rig.Oncoming(v.id, truck)) continue;
            if (MathF.Abs(v.Position.Y - truck.Origin.Y) > 8f) continue;
            var (along, across) = truck.ToLocal(v.Position);
            // Close by, straight ahead is enough. Further off the road may bend, so follow the route.
            bool inLane = along < 60f ? MathF.Abs(across) < 2.2f
                        : Geometry.OnRoute(route, v.Position) is { Off: < 2.2f };
            if (inLane && along > front && along < front + look && along - front < distance)
                (slow, distance) = (v, along - front);
        }

        if (slow == null)
        {
            slowSince = -1;
            Show("NO NEED: nothing slow ahead", White, lanes, $"Ahead: clear within {look:F0} m", mine);
            return;
        }

        string seen = $"Ahead: vehicle at {slow.speed * 3.6f:F0} km/h, {distance:F0} m";
        if (slow.speed > wanted - 8f / 3.6f || slow.speed > speed + 1f || slow.speed < 5f)
        {
            slowSince = -1;
            Show(slow.speed < 5f ? "NO OVERTAKE: it is almost stopped"
                 : slow.speed > speed + 1f ? "NO NEED: it is pulling away"
                 : "NO NEED: it is about your cruise speed", White, lanes, seen, mine);
            return;
        }

        var unmet = new List<string>();
        if (blinker != 0) unmet.Add("your indicator is on");
        if (ExitCoach.Near) unmet.Add("your exit is near");
        if (leftLane != true) unmet.Add(leftLane == null ? "cannot tell the lanes here" : "no lane to your left");
        else if (!Free(rig, traffic, speed, -1, rear - 10f, front + MathF.Max(40f, speed * 2f))) unmet.Add("left lane is not free");
        if (TurnWatch.Turning(planned, truck.Origin, 1, ClearToStart) || TurnWatch.Turning(planned, truck.Origin, -1, ClearToStart))
            unmet.Add("your route turns soon");
        if (!RoadEnough(planned, truck, MathF.Max(200f, speed * 8f))) unmet.Add("this road piece ends too soon");
        try
        {
            if (JunctionAhead(planned, truck, ClearToStart)) unmet.Add($"junction within {ClearToStart:F0} m");
            else if (MergeAhead.Find(planned, truck) != null) unmet.Add("lane join on your route");
        }
        catch { unmet.Add("cannot read the route ahead"); }

        if (unmet.Count > 0)
        {
            slowSince = -1;
            Show("CONDITIONS NOT MET", Amber, unmet.Select(u => $"- {u}").Prepend(seen).Prepend(lanes).ToArray());
            return;
        }

        // Give it a few seconds: it may speed up or turn off.
        if (slowSince < 0) slowSince = now;
        if (now - slowSince < 3)
        {
            Show($"WAITING {Math.Ceiling(3 - (now - slowSince)):F0} s to see if it changes", Amber, lanes, seen, mine);
            return;
        }

        passing = slow.id;
        yours = wanted;
        Signal(-1, now, $"Preparing to change lanes: passing a {slow.speed * 3.6f:F0} km/h vehicle");
        state = State.Passing;
        since = now;
        slowSince = -1;
        Show("CHANGING LANES left", Amber, lanes, seen, mine);
    }

    // Points along the route from where you are.
    private static List<Vector3> RouteAhead(PlannedPathData planned, Vector3 truck, float reach)
    {
        var points = new List<Vector3>();
        try
        {
            float here = planned.GetFactorForPoint(truck) * planned.TotalLength;
            for (float s = 0f; s <= reach && here + s <= planned.TotalLength; s += 5f)
                if (planned.InterpolateDist(here + s, affectLaneChange: false) is { } point) points.Add(point.Position);
        }
        catch { } // the path can end or change under us
        return points;
    }

    private void MovingBack(double now, bool? leftLane)
    {
        state = State.Back;
        since = now;
        leftBefore = leftLane == true;
        Rig.PassGap = null;
        Rig.ReturnSide = 1; // the merge helper keeps the speed until the change is done
        Show("MOVING BACK right", Green);
    }

    private void Finish(double now, string why)
    {
        Reset();
        state = State.Resting;
        since = now;
        Say(why);
        Show(why.ToUpperInvariant(), White);
    }

    // Why the route wants you on the right soon, or null.
    private static string? Needed(PlannedPathData planned, Unit truck)
    {
        try
        {
            if (TurnWatch.Turning(planned, truck.Origin, 1, NeededWithin)) return "your route goes right soon";
            if (JunctionAhead(planned, truck, NeededWithin)) return "junction coming up";
            if (ExitCoach.Near) return "your exit is near";
            if (MergeAhead.Find(planned, truck) is { Side: 1 }) return "your route moves right soon";
        }
        catch { return "cannot read the route ahead"; }
        return null;
    }

    private static bool RoadEnough(PlannedPathData planned, Unit truck, float metres)
    {
        try { return RoadLeft(planned, truck) >= metres; }
        catch { return false; }
    }

    // Metres of the road piece you are on still ahead; none on a junction.
    private static float RoadLeft(PlannedPathData planned, Unit truck)
    {
        PlannedItem? item = planned.PlannedPath.FirstOrDefault();
        if (item == null || item.prefabPath != null) return 0f;
        float at = item.GetFactorFor(truck.Origin);
        return ((int)item.direction == 1 ? at : 1f - at) * item.GetLength();
    }

    // A junction or roundabout within reach, or too little route known to tell.
    private static bool JunctionAhead(PlannedPathData planned, Unit truck, float reach)
    {
        float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength, start = 0f;
        if (planned.TotalLength - here < 150f) return true;
        foreach (var item in planned.PlannedPath.ToArray())
        {
            float end = start + item.GetLength();
            if (item.prefabPath is { } path && path.Prefab.Prefab.Nodes.Count >= 3 && end > here && start < here + reach)
                return true;
            start = end;
        }
        return false;
    }

    // Nothing beside you or closing from behind, and nobody in the stretch ahead.
    private static bool Free(List<Unit> rig, TrafficData traffic, float speed, int side, float from, float to)
    {
        if (Rig.Occupied(rig, speed, side)) return false;
        return !traffic.vehicles.Any(v =>
        {
            if (v.Position == Vector3.Zero || Rig.Oncoming(v.id, rig[0])) return false;
            var (along, across) = rig[0].ToLocal(v.Position);
            across *= side;
            if (across < 2f || across > 7f) return false;
            float closing = MathF.Max(v.speed - speed, 0f) * 4f; // where a faster one will be shortly
            return along + v.Size.Z / 2 + closing >= from && along - v.Size.Z / 2 <= to;
        });
    }

    private void Signal(int side, double now, string why)
    {
        Indicator.Press(channel, side);
        pressed = side;
        pressedAt = now;
        Say(why);
    }

    private void Say(string why)
    {
        lastAction = why;
        sinceAction.Restart();
        Rig.Report($"Auto overtake: {why}");
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Overtake",
            Title = "Auto overtake",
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
