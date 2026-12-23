using System.Numerics;
using BlindSpotBeeper;
using CrossTraffic;

/// <summary>What the drives of 19 to 21 December showed, and turn desire. North is -z, east (right) is +x.</summary>
static class Dec21Tests
{
    static Vector3 P(double x, double z) => new((float)x, 0, (float)z);
    static readonly Vector3 North = new(0, 0, -1);
    static Vector3[] Seg(Vector3 a, Vector3 b, int n = 20) => Enumerable.Range(0, n + 1).Select(i => Vector3.Lerp(a, b, i / (float)n)).ToArray();
    // An arc from a point going a way (0 north, 90 east), turning right (+) or left by so many degrees.
    static Vector3[] Arc(Vector3 from, double way, double radius, double turn, int n = 16)
    {
        double w = way * Math.PI / 180, side = Math.Sign(turn), t = Math.Abs(turn) * Math.PI / 180;
        double cx = from.X + side * radius * Math.Cos(w), cz = from.Z + side * radius * Math.Sin(w);
        return Enumerable.Range(0, n + 1).Select(i =>
        {
            double a = w + side * t * i / n;
            return P(cx - side * radius * Math.Cos(a), cz - side * radius * Math.Sin(a));
        }).ToArray();
    }

    // Drives a truck with turn desire, lane keep and the brake as the plugin does. Signal given at the start.
    static (Vector3 End, float Worst, float TopTurn, bool Done, List<string> Notes, double Yaw) Drive(
        List<Vector3[]> lanes, Vector3 at, int side, float cruise, Func<Vector3[], int>? way = null, bool free = true,
        double seconds = 60, double steerAt = 999, double cancelAt = 999, float gain = -0.16f)
    {
        var d = new TurnDesire(); var k = new LaneKeep();
        double yaw = 0, kappa = 0; float v = cruise, steer = 0, worst = 0, top = 0; bool was = false, done = false;
        var notes = new List<string>();
        for (double t = 1; t < seconds; t += 0.05)
        {
            var f = new Vector3((float)Math.Sin(yaw), 0, -(float)Math.Cos(yaw));
            var pos = at;
            var o = d.Step(new DesireView(t, true, t > steerAt, t < 1.04 ? side : 0, t > cancelAt && t < cancelAt + 0.06, v, at, f, free,
                (s, within, over) => LanePath.Turning(lanes, pos, f, 220f, s, within, over, way)));
            if (o.Note != null) notes.Add(o.Note);
            if (d.Now == TurnDesire.State.Off && o.Note?.Contains("handing back") == true) { done = true; break; }
            var line = o.Path ?? LanePath.Follow(lanes, at, f, 220f);
            bool going = d.Now == TurnDesire.State.Going;
            if (going && !was) k.Rearm();
            was = going;
            var s2 = LaneSight.Of(line, at, f, v);
            var r = k.Step(new KeepView(t, true, true, !going, 1, v, s2.Offset, s2.Heading, s2.Bend, s2.Left, (float)kappa, gain * SteerLearner.Soft(v), steer, Asked: going));
            if (r.Steer is float st) steer = st;
            else if (!going) steer = 0;
            if (going) worst = MathF.Max(worst, MathF.Abs(s2.Offset));
            float brake = o.Limit < 900f ? BendSpeed.Brake(v, o.Limit) : 0f;
            v = MathF.Max(1f, v + 0.05f * (brake > 0f ? -35f * brake : v < cruise ? 0.6f : 0f));
            kappa += (gain * SteerLearner.Soft(v) * steer - kappa) * 0.05 / 0.5;
            yaw += kappa * v * 0.05;
            top = MathF.Max(top, (float)Math.Abs(kappa) * v * v);
            at += new Vector3((float)Math.Sin(yaw), 0, -(float)Math.Cos(yaw)) * v * 0.05f;
        }
        return (at, worst, top, done, notes, yaw * 180 / Math.PI);
    }

    public static void Run(Action<string, bool> check)
    {
        // ---------- 4: forks. A side street that leaves towards the GPS side but dead-ends; the real way bends there later.
        var road = Seg(P(0, 0), P(0, -50));
        var on = Seg(P(0, -50), P(0, -90)); var on2 = Arc(P(0, -90), 0, 60, 60, 20); var on3 = Seg(on2[^1], on2[^1] + new Vector3(87, 0, -50));
        var stub = Arc(P(0, -50), 0, 25, 70, 10);                             // 30 m, ends nearer the GPS chord than the road does
        var gps = new List<Vector3> { P(0, 0), P(0, -50), on2[^1], on3[^1] };
        var g = LanePath.Follow([road, stub, on, on2, on3], P(0, -2), North, 200f, gps: gps)!;
        check($"dec21 fork: blocked side street on the GPS's side is not taken (ends {g.Points[^1].X:F0}, {g.Points[^1].Z:F0})", LanePath.ToLine(on3, g.Points[^1]) < 1f || LanePath.ToLine(on2, g.Points[^1]) < 1f);
        // The GPS turns right 40 m into a street whose first piece looks almost straight.
        var slip = Seg(P(0, -50), P(3, -70)); var slip2 = Arc(P(3, -70), 8.5, 20, 80); var east = Seg(slip2[^1], slip2[^1] + new Vector3(100, 0, 0));
        var straight = Seg(P(0, -50), P(0, -70)); var straight2 = Seg(P(0, -70), P(0, -250));
        var turnsOff = new List<Vector3> { P(0, 0), P(0, -50), east[0], east[^1] };
        var s = LanePath.Follow([road, straight, straight2, slip, slip2, east], P(0, -2), North, 200f, gps: turnsOff)!;
        check($"dec21 fork: the turn is seen past a first piece that looks straight (ends {s.Points[^1].X:F0}, {s.Points[^1].Z:F0})", s.Points[^1].X > 60f);
        var loops = new List<Vector3[]> { road };
        for (int i = 0; i < 24; i++) for (int j = 0; j < 24; j++) { loops.Add(Seg(P(i * 8, -50 - j * 8), P(i * 8, -58 - j * 8), 4)); loops.Add(Seg(P(i * 8, -50 - j * 8), P(i * 8 + 8, -58 - j * 8), 4)); }
        var clock = System.Diagnostics.Stopwatch.StartNew();
        LanePath.Follow(loops, P(0, -2), North, 200f, gps: turnsOff);
        check($"dec21 fork: a maze of 1100 lanes in {clock.ElapsedMilliseconds} ms", clock.ElapsedMilliseconds < 400);

        // ---------- 10: which way lanes run.
        var ways = new LaneWays(); var mineLane = Seg(P(0, 0), P(0, -100)); var theirs = Seg(P(-4.5, 0), P(-4.5, -100));
        for (int i = 0; i < 20; i++) { ways.Vote(LaneWays.RightHalf, i, mineLane, true); ways.Vote(LaneWays.LeftHalf, 100 + i, theirs, false); ways.Vote(LaneWays.LeftHalf, 100, theirs, true); }
        check($"dec21 ways: learnt from 20 cars, each counted once ({ways})", ways.Way(1) == 1 && ways.Way(2) == -1 && ways.Way(3) == 1);
        check("dec21 ways: nothing claimed before that", new LaneWays().Way(1) == 0 && new LaneWays().Way(3) == 1);
        check("dec21 ways: a car is on the lane under it", LaneWays.On([mineLane, theirs], P(-4.3, -40), new(0, 0, 9)) is { Along: false } w0 && w0.Lane == theirs);
        // 21 Dec 22:40:52: road bends right; past the joint the oncoming lane's line starts straighter ahead than your own.
        var joint = Seg(P(0, 0), P(0, -60)); var ownOn = Arc(P(0, -60), 0, 90, 60, 20); var oncomingOn = Arc(P(-0.8, -60), 0, 400, 12, 20);
        int Kind(Vector3[] l) => l == oncomingOn ? -1 : 1;
        var blind = LanePath.Follow([joint, oncomingOn, ownOn], P(0, -2), North, 140f)!; var knows = LanePath.Follow([joint, oncomingOn, ownOn], P(0, -2), North, 140f, way: Kind)!;
        check($"dec21 ways: green line used to run onto the oncoming lane, not any more ({blind.Points[^1].X:F0} -> {knows.Points[^1].X:F0})", blind.Points[^1].X < 20f && knows.Points[^1].X > 25f);
        var wrongWay = LanePath.Follow([mineLane, theirs], P(-4.5, -10), North, 60f, way: l => l == theirs ? -1 : 1);
        check("dec21 ways: on the oncoming lane yourself: still a line, marked", wrongWay is { Against: true });

        // ---------- 11: a standing vehicle would go the way its nose points; the axis runs nose to tail.
        var facing = new Body(1, P(0, -20), default, 0, 5, North);
        check("dec21 axis: standing car facing you goes towards you", Vector3.Dot(facing.Going, North) < -0.99f);
        check("dec21 axis: moving car goes where it moves", Vector3.Dot(new Body(1, default, new(0, 0, -9), 0, 5, North).Going, North) > 0.99f);

        // ---------- 5: oncoming beside you, then a change into that lane.
        var b = new OncomingBeside();
        b.Note(1, 4, -5f, -9f);
        check("dec21 oncoming: remembered on the left, not the right, for a while", b.Is(-1, 10) && !b.Is(1, 10) && !b.Is(-1, 20));
        b.Note(2, 0, -5f, 12f);
        check("dec21 oncoming: a car going your way there clears it", !b.Is(-1, 3));
        b.Note(4, 60, -5f, -9f);
        check("dec21 oncoming: a far one says nothing", !b.Is(-1, 5));

        // 22:41:10: oncoming cars passing on the right.
        WrongWay Usual(int side) { var x = new WrongWay(); for (int i = 0; i < 12; i++) x.Note(i, i, 5f, side * 4.5f, -15f, 0f); return x; }
        var ww = Usual(-1);
        check("dec21 wrong way: oncoming on the left is normal", !ww.Step(12));
        ww.Note(50, 78, 7f, 7.6f, -40f, 0f); bool one = ww.Step(50); ww.Note(50.4, 80, 12f, 2.6f, -20f, 0f);
        check("dec21 wrong way: two on the right: against the traffic, until 20 s after", !one && ww.Step(50.5) && !ww.Step(72));
        ww.Note(80, 90, 7f, 4f, -20f, 0f); ww.Note(81, 91, 7f, 4f, -20f, 0f); ww.Note(82, 92, 0f, 4f, 20f, 0f);
        check("dec21 wrong way: a car going your way there: not so", !ww.Step(83));
        ww.Note(110, 93, 7f, 4f, -6f, 9f); ww.Note(111, 94, 7f, 4f, -6f, 9f);
        check("dec21 wrong way: cars crossing at a junction do not count", !ww.Step(112));
        var uk = Usual(1); uk.Note(50, 200, 5f, -4f, -15f, 0f); uk.Note(51, 201, 5f, -4f, -15f, 0f);
        check("dec21 wrong way: mirrored where traffic keeps left", !Usual(1).Step(12) && uk.Step(52));

        // ---------- 6: nose to nose in a lane the map calls yours.
        var second = Seg(P(4.5, 0), P(4.5, -100));
        check("dec21 wrong side: home is the next lane to the right", LaneWays.NextRight([mineLane, theirs, second], P(0, -30), North, _ => 0) is { } h && MathF.Abs(h.X - 4.5f) < 0.1f);
        check("dec21 wrong side: not if that one runs against you", LaneWays.NextRight([mineLane, second], P(0, -30), North, _ => -1) == null);
        check("dec21 wrong side: no lane there, no going", LaneWays.NextRight([mineLane, theirs], P(0, -30), North, _ => 0) == null);
        var ws = new WrongSide(); bool acted = false; string said = "";
        for (double t = 0; t < 30; t += 0.1)
        {
            var o = ws.Step(new WrongView(t, true, true, false, false, 0f, 1, -0.16f, -4.5f, 0f, false, 16f, 0f, 0f, [new Near(11f, 0.2f, 0f, 5f, true)], false, false));
            if (o.Owns || o.BackUp > 0f) { acted = true; said += o.Note; }
        }
        check($"dec21 wrong side: with that home it acts, after standing 10 s ({said})", acted);

        // ---------- 7: barriers.
        var toll = new Toll(); float away = 30f, speed = 5f; int presses = 0; double firstPress = -1, firstInch = -1, lastPress = 0; float spot = 5f;
        for (double t = 0; t < 200; t += 0.05)
        {
            var (pedal, press) = toll.Step(t, away, 1, 3f, speed, true, false);
            if (press) { presses++; lastPress = t; if (firstPress < 0) firstPress = t; }
            if (toll.StopAt < spot && firstInch < 0) firstInch = t;
            speed = Math.Clamp(speed + 0.05f * (pedal > 0 ? -12f * pedal : pedal < 0 ? -pedal * 4f : 0.3f), 0f, 6f);
            away -= speed * 0.05f;
        }
        check($"dec21 barrier: waits 5 s before inching ({firstInch - firstPress:F1} s after the first Enter)", firstInch - firstPress is > 4.5 and < 7.5);
        check($"dec21 barrier: dead barrier: gives up and stands ({presses} presses, last at {lastPress:F0} s, {away:F1} m, {speed:F2} m/s)", toll.GaveUp && lastPress < 100 && speed < 0.1f && away > Toll.Farthest - 1.5f);
        toll.Step(201, away, 2, 1f, 0f, true, false); toll.Step(202, away, 3, 0f, 0f, true, false);
        check("dec21 barrier: opens after all: goes on", !toll.GaveUp && toll.Step(203, away, 3, 0f, 0f, true, false).Pedal <= 0f);

        // ---------- 8, A: standing in a booth.
        var tg = new TollGuide(); var posts = new List<Post> { new(1, new(0, -60), 1) };
        GuideOut Guide(double t, float z, float v, float yaw = 0f) => tg.Step(new GuideView(t, true, true, v, -0.16f, false, new(3.4f, z),
            new(MathF.Sin(yaw), -MathF.Cos(yaw)), 16f, 0f, posts, Enumerable.Range(0, 40).Select(i => new Vector2(3f, 20 - 5 * i)).ToList()));
        for (double t = 1; t < 7; t += 0.1) Guide(t, -(float)(t - 1) * 9f, 9f);
        float held = tg.Steer;
        for (double t = 7; t < 200; t += 0.1) Guide(t, -54f, 0f, 0.05f);
        check($"dec21 booth: standing for three minutes leaves the wheel alone ({held:F3} -> {tg.Steer:F3})", tg.Now == TollGuide.State.On && MathF.Abs(tg.Steer - held) < 0.001f);
        var rolled = Guide(200.1, -53.9f, -0.5f, 0.05f);
        check($"dec21 booth: rolling back lets go ({rolled.Note})", rolled.Note?.Contains("rolling backwards") == true);

        // ---------- 9: reasons.
        var why = new FsdAwareness.WhyLog();
        check("dec21 why: braking names its reason", why.Action(5, "t", "braking", 0, "Cross traffic", "slow traffic 38 m ahead").EndsWith("Cross traffic: slow traffic 38 m ahead"));
        check("dec21 why: without one it says so", why.Action(5, "t", "braking", 0, "Cross traffic", "").Contains("no reason given"));

        // ---------- B: bends and exits.
        var exit = Seg(P(0, 0), P(0, -200)).Concat(Arc(P(0, -200), 0, 90, 90, 40)).Select(p => new Vector2(p.X, p.Z)).ToList();
        float lim = BendSpeed.Limit(exit, 4.5f, 2.5f);
        check($"dec21 bend: 170 km/h, 90 m exit in 200 m: {lim * 3.6f:F0} km/h now", lim is > 30f and < 40f && BendSpeed.Brake(47f, lim) > 0.2f);
        var jumpy = Seg(P(0, 0), P(0, -100)).Concat(Seg(P(4.5, -100.5), P(4.5, -300))).Select(p => new Vector2(p.X, p.Z)).ToList();
        check($"dec21 bend: a lane jump in the route is no bend ({BendSpeed.Limit(jumpy, 4.5f):F0})", BendSpeed.Limit(jumpy, 4.5f) > 900f);
        check("dec21 bend: a wide motorway bend at 130 km/h is fine", BendSpeed.Limit(Arc(P(0, 0), 0, 500, 40, 80).Select(p => new Vector2(p.X, p.Z)).ToList(), 4.5f) > 36f);

        // ---------- Green before blue.
        check($"dec21 trust: the jump is found where it is ({BendSpeed.Jump(jumpy, 140f)})", BendSpeed.Jump(jumpy, 140f) is > 92f and < 102f);
        check("dec21 trust: a bend is no jump", BendSpeed.Jump(exit, 260f) == null);
        check("dec21 trust: a normal lane change's slope is no jump", BendSpeed.Jump(Enumerable.Range(0, 100).Select(i => new Vector2(4.5f * Math.Clamp((i * 2 - 40) / 80f, 0, 1), -2 * i)).ToList(), 150f) == null);
        var tr = new RouteTrust();
        check("dec21 trust: jump 30 m ahead at 100 km/h: green", tr.Bad(1, 28f, 30f, 0f, false, true));
        check("dec21 trust: past it, blue 4.5 m beside: still green, then blue again", tr.Bad(3, 28f, null, 4.5f, false, true) && !tr.Bad(9, 28f, null, 4.5f, false, true));
        check("dec21 trust: slow, or no green line: blue", !new RouteTrust().Bad(1, 12f, 10f, 0f, false, true) && !new RouteTrust().Bad(1, 28f, 30f, 0f, false, false));

        // ---------- C: rolling back.
        var rg = new ReverseGuard(); float rs = 0f, z2 = 0f; int gear = -1, drives = 0; string notes = "";
        for (double t = 0; t < 20; t += 0.05)
        {
            var o = rg.Step(new ReverseGuard.View(t, true, false, gear, rs, 0f, 1f, new(0, z2), new(0, -1)));
            if (o.Drive) { drives++; gear = 1; }
            if (o.Note != null) notes += o.Note + ". ";
            rs = o.Brake > 0.2f ? MathF.Min(0f, rs + 0.05f * 8f) : gear < 0 ? rs - 0.05f * 1.5f : MathF.Min(rs + 0.05f, 3f);
            z2 -= rs * 0.05f;
        }
        check($"dec21 rollback: stopped, in drive, forward again ({z2:F1} m back, {drives} press, {notes})", drives >= 1 && rs > 1f && notes.Contains("handing back"));
        var mine = new ReverseGuard(); bool meddled = false;
        for (double t = 0; t < 6; t += 0.05) meddled |= mine.Step(new ReverseGuard.View(t, true, false, -1, -1.5f, t < 2 ? 0.5f : 0f, 0f, new(0, (float)t), new(0, -1))).Brake > 0f;
        check("dec21 rollback: you backing up yourself is left alone", !meddled);

        // ---------- D, E, zero-distance changes, roundabouts, false steering, fast lane.
        check("dec21 change: 36 m at 99 km/h is too late, 120 m is not", ChangeMath.TooLate(36f, 27.5f, 4.2f) && !ChangeMath.TooLate(120f, 27.5f, 4.2f));
        check("dec21 change: slow in town it still fits", !ChangeMath.TooLate(27f, 9f, 4.2f));
        check("dec21 change: almost across: finish it", !ChangeMath.TooLate(20f, 27f, 0.9f));
        check("dec21 gap: 22:43:39, cars 30 m ahead doing 40 at 52 km/h: wait", ChangeMath.TooClose(4f, 14.4f, [(37f, 5f, 11.1f)]));
        check("dec21 gap: same speed 30 m ahead: fine", !ChangeMath.TooClose(4f, 14.4f, [(37f, 5f, 14.4f)]));
        check("dec21 roundabout: signals near the exit only", !ChangeMath.SignalOut(50f, 7f) && ChangeMath.SignalOut(25f, 7f) && !ChangeMath.SignalOut(-1f, 7f));
        check("dec21 wheel: false full lock is not you, a real one is", !YourWheel.Steers(-1f, -0.01f, 0f) && !YourWheel.Steers(1f, 0.2f, 0.2f) && YourWheel.Steers(-1f, -0.3f, 0f) && YourWheel.Steers(0.4f, 0f, 0f));
        var q = new QueuePush(); PushOut pushed = default; bool owned = false;
        for (double t = 0; t < 12; t += 0.1)
        {
            pushed = q.Step(new PushView(t, true, true, 0f, -0.185f, false, 16f, 0f, 0f, 0f, [new PushCar(12f, 0f, 0f, 5f), new PushCar((float)(-50 + t * 22 % 100), -4.5f, 22f, 5f)]));
            owned |= pushed.Steer != null;
        }
        check($"dec21 queue push: left lane at 80 km/h: stays put ({q.Status})", !owned && q.Status.Contains("fast"));

        // ---------- Whose signal.
        var sw = new SignalWatch();
        check("dec21 signal: yours", sw.Step(1, 30, false) == (1, false) && sw.Step(1, 30, false) == (0, false) && sw.Step(0, 30, false) == (0, true));
        check("dec21 signal: pressed by a program", sw.Step(-1, 0.2, false) == (0, false) && sw.Step(0, 30, false) == (0, false));
        check("dec21 signal: Pathfinding calls it its own", sw.Step(1, 30, true).Given == 0);
        check("dec21 signal: yours, switched off by a program after a change: still wanted", sw.Step(0, 30, false) == (0, false) && sw.Step(1, 30, false).Given == 1 && !sw.Step(0, 0.1, false).Cancelled);

        // ---------- Turn desire. A crossing 80 m ahead: straight on, a sharp right (12 m), a left across the other lane (16 m).
        var toCross = Seg(P(0, 10), P(0, -80), 30); var over2 = Seg(P(0, -80), P(0, -105)); var after = Seg(P(0, -105), P(0, -300), 40);
        var rightTurn = Arc(P(0, -80), 0, 12, 90); var rightRoad = Seg(P(12, -92), P(200, -92), 40);
        var leftTurn = Arc(P(0, -80), 0, 16, -90); var leftRoad = Seg(P(-16, -96), P(-200, -96), 40);
        List<Vector3[]> town = [toCross, over2, after, rightTurn, rightRoad, leftTurn, leftRoad];
        var r1 = Drive(town, P(0, 0), 1, 13.9f);
        check($"desire: sharp right in town: turned, at the right pace (worst {r1.Worst:F1} m, {r1.TopTurn:F1} m/s², yaw {r1.Yaw:F0}; {string.Join(" | ", r1.Notes)})", r1.Done && r1.Worst < 1.6f && r1.TopTurn < 3.6f && MathF.Abs(r1.End.Z + 92) < 1f);
        var l1 = Drive(town, P(0, 0), -1, 13.9f);
        check($"desire: left turn (worst {l1.Worst:F1} m, {l1.TopTurn:F1} m/s², yaw {l1.Yaw:F0})", l1.Done && l1.Worst < 1.6f && l1.TopTurn < 3.6f && MathF.Abs(l1.End.Z + 96) < 1f);
        // A filling station off-ramp from the right lane of a motorway, 90 km/h; from the right lane and from the lane beside.
        var m1 = Seg(P(0, 10), P(0, -190), 50); var m2 = Seg(P(0, -190), P(0, -240)); var m3 = Seg(P(0, -240), P(0, -900), 60);
        var n1 = Seg(P(-4.5, 10), P(-4.5, -190), 50); var n2 = Seg(P(-4.5, -190), P(-4.5, -240)); var n3 = Seg(P(-4.5, -240), P(-4.5, -900), 60);
        var o1 = Arc(P(0, -190), 0, 200, 16); var o2 = Seg(o1[^1], o1[^1] + new Vector3(27.6f, 0, -96f)); var o3 = Arc(o2[^1], 16, 60, 60, 24);
        double endWay = 76 * Math.PI / 180; var o4 = Seg(o3[^1], o3[^1] + new Vector3((float)Math.Sin(endWay), 0, -(float)Math.Cos(endWay)) * 150f, 30);
        List<Vector3[]> motorway = [m1, m2, m3, n1, n2, n3, o1, o2, o3, o4];
        var e1 = Drive(motorway, P(0, 0), 1, 25f);
        check($"desire: motorway off-ramp from the right lane (worst {e1.Worst:F1} m, {e1.TopTurn:F1} m/s², ends x {e1.End.X:F0}; {string.Join(" | ", e1.Notes)})", e1.Done && e1.Worst < 1.6f && e1.End.X > 8f && e1.TopTurn < 4f);
        var e2 = Drive(motorway, P(-4.5, 0), 1, 25f);
        check($"desire: from the lane beside it: over first, then off (worst {e2.Worst:F1} m, ends x {e2.End.X:F0}; {string.Join(" | ", e2.Notes)})", e2.Done && e2.End.X > 8f && e2.Worst < 2f);
        var e3 = Drive(motorway, P(-4.5, 0), 1, 25f, free: false, seconds: 9);
        check($"desire: a vehicle beside you: waits ({string.Join(" | ", e3.Notes)})", MathF.Abs(e3.End.X + 4.5f) < 0.3f && e3.Notes.Count == 1);
        var no = Drive(motorway, P(0, 0), -1, 25f, way: l => l == n1 || l == n2 || l == n3 ? -1 : 1, seconds: 20);
        check($"desire: left, where only oncoming lanes are: nothing ({string.Join(" | ", no.Notes)})", !no.Done && MathF.Abs(no.End.X) < 0.5f && no.Notes.Count == 1);
        var c1 = Drive(town, P(0, 0), 1, 13.9f, cancelAt: 3, seconds: 12);
        check($"desire: signal switched off before the turn: goes straight on ({string.Join(" | ", c1.Notes)})", MathF.Abs(c1.End.X) < 1f && c1.Notes.Any(n => n.Contains("cancelled")));
        var y1 = Drive(town, P(0, 0), 1, 13.9f, steerAt: 6, seconds: 7);
        check($"desire: you steer: lets go ({string.Join(" | ", y1.Notes)})", y1.Notes.Any(n => n.Contains("you steered")));
        var bendOnly = new List<Vector3[]> { Seg(P(0, 10), P(0, -80), 30), Arc(P(0, -80), 0, 150, 40, 30) };
        check("desire: a road that only bends is no turn-off", LanePath.Turning(bendOnly, P(0, 0), North, 200f, 1, 200f, 40f) == null);
    }
}
