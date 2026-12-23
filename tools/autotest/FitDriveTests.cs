using System.Numerics;
using Autonomy;

public static class FitDriveTests
{
    const float Gain = -0.155f;
    static readonly bool Trace = Environment.GetEnvironmentVariable("FITTRACE") != null;

    // Drives the whole thing: planner, take-over, wheel with a lag, truck and trailer. Returns the least air and where it ended.
    static (float Air, float Off, bool Steered, bool Let, float End, float Top) Drive(ObstacleField field, Vector3[] route, bool trailer, float speed, float seconds, Func<double, bool>? you = null, ObstacleField? rails = null)
    {
        var truck = RigUnit.Truck(4.9f, 1.1f, 1.275f);
        var model = trailer ? new RigModel(truck, RigUnit.Trailer(7.7f, 1.4f, 12f, 1.28f)) : new RigModel(truck);
        var poses = model.Straight(new(route[0].X, route[0].Z), Vector2.Normalize(new(route[1].X - route[0].X, route[1].Z - route[0].Z)));
        var planner = new FitJudge();
        var drive = new FitDrive();
        FitPlan? fit = null;
        double planAt = -1;
        float wheel = 0f, v = speed, air = 9f, top = 0f;
        bool steered = false, let = false;
        const float dt = 0.05f;
        for (int i = 0; i * dt < seconds; i++)
        {
            double t = i * dt;
            Vector2 nose = poses[0].At(4.9f);
            if (i % 4 == 0)
            {
                fit = planner.Plan(new TightInput { Path = FitDrive.FromHere(route, nose, poses[0].Forward), Rig = model, Poses = poses, Field = field, Speed = v, Curvature = wheel * Gain, MaxLeft = 2.2f, MaxRight = 2.2f }, rails ?? ObstacleField.Empty);
                planAt = t;
            }
            var plan = fit!.Plan;
            var o = drive.Step(new FitView(t, true, you?.Invoke(t) ?? false, v, fit, t - planAt, plan.Steer(model, poses[0], v), Gain, wheel, model.Length));
            if (Trace && i % 20 == 0) Console.WriteLine($"   t {t:F1} z {nose.Y:F1} x {nose.X:F2} v {v:F1} {plan.Verdict} stop {plan.StopAhead:F1} pinch {plan.Pinch?.Ahead:F1} {plan.Pinch?.Left:F2}|{plan.Pinch?.Right:F2} off10 {plan.OffsetAt(10):F2} max {plan.Offset.DefaultIfEmpty().Max(MathF.Abs):F2} steer {o.Steer:F3} cap {o.Cap:F1} {o.Panel}");
            // Without it the route is followed exactly, as lane assist would.
            float want = o.Steer ?? Follow(route, poses[0], v) / Gain;
            steered |= o.Steer != null; let |= o.Let;
            wheel += Math.Clamp(want - wheel, -1f, 1f) * MathF.Min(1f, dt / 0.25f);
            // The pedals as cross traffic works them, with a loaded truck's brakes.
            float pedal = Wish.Pedal(v, o.Cap, null, o.StopIn, o.End);
            v = MathF.Max(0f, v + (pedal > 0f ? -5f * pedal : Math.Clamp(MathF.Min(speed, o.Cap ?? 99f) - v, 0f, 1f)) * dt);
            float turn = wheel * Gain * v * dt;            // right positive
            Vector2 f = poses[0].Forward, turned = Vector2.Normalize(new(f.X * MathF.Cos(turn) - f.Y * MathF.Sin(turn), f.X * MathF.Sin(turn) + f.Y * MathF.Cos(turn)));
            Vector2 axle = poses[0].Axle + turned * v * dt;
            model.Step(poses, axle + turned * 4.9f);
            poses[0] = new RigPose(axle, turned);
            for (int k = 0; k < model.Count; k++)
            {
                var (l, r) = field.Room(model.BoxOf(k, poses[k]), 0f);
                air = MathF.Min(air, MathF.Min(l, r));
            }
            top = MathF.Max(top, MathF.Abs(wheel));
        }
        var end = poses[0].At(4.9f);
        return (air, end.X, steered, let, end.Y, top);
    }

    static float Follow(Vector3[] line, RigPose truck, float v)
    {
        Vector2 nose = truck.At(4.9f);
        float look = MathF.Max(4f, v * 0.8f);
        var aim = line.Select(p => new Vector2(p.X, p.Z)).Where(p => Vector2.Dot(p - nose, truck.Forward) > look).DefaultIfEmpty(nose + truck.Forward * look).First();
        Vector2 d = Vector2.Normalize(aim - nose), f = truck.Forward;
        return Math.Clamp(MathF.Tan(Math.Clamp(MathF.Atan2(f.X * d.Y - f.Y * d.X, Vector2.Dot(f, d)), -1f, 1f)) / 4.9f, -0.15f, 0.15f);
    }

    static ObstacleField Posts(params (float X, float Z, float R)[] posts)
    {
        var all = new List<Column>();
        foreach (var (x, z, r) in posts)
            for (float a = -r; a <= r; a += 0.1f) for (float b = -r; b <= r; b += 0.1f) all.Add(new(x + a, z + b, 0f, 3f));
        return new ObstacleField(all);
    }

    static Vector3[] Straight(float from, float to) => Enumerable.Range(0, (int)((from - to) / 2f)).Select(i => new Vector3(0, 0, from - 2f * i)).ToArray();

    public static void Run(Action<string, bool> check)
    {
        var road = Straight(120, -160);
        var free = Drive(Posts((3.2f, 0, 0.3f), (-3.2f, 0, 0.3f)), road, true, 12f, 18f);
        check($"plenty of room: never takes the wheel (least air {free.Air:F2} m)", !free.Steered && free.Air > 1.2f);

        // A post right where the route runs: 1.1 m right of its middle.
        var post = Posts((1.1f, 0, 0.2f));
        foreach (bool trailer in new[] { false, true })
        {
            var r = Drive(post, road, trailer, 11f, 26f);
            check($"post in the way, {(trailer ? "with trailer" : "truck alone")}: past it with {r.Air:F2} m of air, back on the route ({r.Off:F2} m), let go {r.Let}",
                  r.Steered && r.Air > 0.1f && r.Let && MathF.Abs(r.Off) < 0.4f && r.End < -60f);
        }

        // Booth lane 3.3 m wide whose middle is 0.6 m left of the route.
        var booth = Posts(Enumerable.Range(0, 40).SelectMany(i => new[] { (1.2f, -i * 0.4f, 0.15f), (-2.4f, -i * 0.4f, 0.15f) }).ToArray());
        var b = Drive(booth, road, true, 9f, 34f);
        check($"booth off the route: through it with {b.Air:F2} m of air", b.Steered && b.Air > 0.05f && b.End < -40f);

        // A wall right across: stands short of it.
        var wall = Posts(Enumerable.Range(-60, 121).Select(i => (i * 0.25f, 0f, 0.15f)).ToArray());
        var w = Drive(wall, road, true, 11f, 26f);
        check($"wall across the road: stands {w.End:F1} m short of it", w.End is > 0.15f and < 8f && w.Air > 0f);

        // The same post with a railing where it would go around: slows down and leaves it to you.
        var fence = Posts(Enumerable.Range(-100, 200).Select(i => (-1.9f, i * 0.4f, 0.1f)).ToArray());
        var v = Drive(post, road, false, 11f, 9.5f, null, fence);
        check("a railing where it would have to go: does not steer into it", !v.Steered);

        var near = Drive(Posts((1.6f, 0, 0.1f)), road, false, 11f, 20f);
        check($"0.2 m of air on the route itself: leaves the wheel alone (air {near.Air:F2} m)", !near.Steered);

        var you = Drive(post, road, false, 8f, 4f, t => t > 1.5);
        check("you hold the wheel: it lets go", !you.Steered || you.Let);

        // What one wrong reading does at speed, and what a real one does.
        TightPlan Plan(float air, bool blocked) => new()
        {
            Verdict = blocked ? TightVerdict.Blocked : TightVerdict.Clear, Path = road.Take(40).ToArray(), Along = Enumerable.Range(0, 40).Select(i => (float)i).ToArray(),
            Offset = new float[40], Speeds = Enumerable.Repeat(TightPlan.NoCap, 40).ToArray(), StopAhead = blocked ? 30f : null, Pinch = new Pinch(30f, default, air, 2f, 0),
        };
        FitPlan Wall(float air = -1f) => new(Plan(air, true), true, false);
        FitPlan Free() => new(Plan(2f, false), false, false);
        float Worst(FitDrive d, ref double at, int plans, Func<int, FitPlan> which, float speed)
        {
            float most = 0f;
            for (int i = 0; i < plans; i++)
            {
                var plan = which(i);
                for (int tick = 0; tick < 3; tick++, at += 0.05)
                {
                    var o = d.Step(new FitView(at, true, false, speed, plan, 0, 0f, -0.155f, 0f, 14f));
                    most = MathF.Max(most, Wish.Pedal(speed, o.Cap, null, o.StopIn, o.End));
                }
            }
            return most;
        }
        double clock = 0;
        var once = new FitDrive();
        check("one wrong reading at 90 km/h: no brake at all", Worst(once, ref clock, 20, i => i % 5 == 0 ? Wall() : Free(), 25f) == 0f);
        check("two in a row: none either", Worst(once, ref clock, 20, i => i % 6 < 2 ? Wall() : Free(), 25f) == 0f);
        Worst(once, ref clock, 3, _ => Free(), 25f);
        check("five in a row at 90 km/h: eases off, no more", Worst(once, ref clock, 5, _ => Wall(), 25f) is > 0f and < 0.36f);
        check("a wall it keeps seeing: full brake", Worst(once, ref clock, 3, _ => Wall(), 25f) > 0.9f);
        check("the same at 40 km/h: after three", Worst(new FitDrive(), ref clock, 3, _ => Wall(), 11f) > 0.2f);
        check("gone again: the brake is off within half a second", Worst(once, ref clock, 3, _ => Free(), 25f) < 1.01f && Worst(once, ref clock, 3, _ => Free(), 25f) == 0f);
        var edge = new FitDrive();
        Worst(edge, ref clock, 4, _ => Wall(-0.35f), 3f);
        int turns = 0; bool stands = true;
        for (int i = 0; i < 30; i++)
        {
            var o = edge.Step(new FitView(clock += 0.15, true, false, 3f, Wall(i % 2 == 0 ? -0.25f : -0.33f), 0, 0f, -0.155f, 0f, 14f));
            if ((o.StopIn != null && o.End == 0f) != stands) { turns++; stands = !stands; }
        }
        check("just about too deep: stands, and does not go to and fro", turns == 0 && stands);
        var close = new FitDrive();
        Worst(close, ref clock, 5, _ => Wall(-0.1f), 1.4f);
        check("a near miss at 5 km/h: goes on, no brake", Worst(close, ref clock, 5, _ => Wall(-0.1f), 1.4f) < 0.06f);
        check("a near miss 30 m on at 50 km/h: brakes for it, not with all it has", Worst(close, ref clock, 5, _ => Wall(-0.1f), 13.9f) is > 0.4f and < 0.61f);
        check("a near miss at 73 km/h: eases off, no more", Worst(close, ref clock, 5, _ => Wall(-0.1f), 20.3f) < 0.36f);
        var foot = new FitDrive();
        Worst(foot, ref clock, 5, _ => Wall(), 0f);
        var gave = foot.Step(new FitView(clock += 0.05, true, true, 0f, Wall(), 0, 0f, -0.155f, 0f, 14f));
        check("standing before it, your throttle or steering: no brake, no wheel", gave.Cap == null && gave.StopIn == null && gave.Steer == null);
        var old = new FitDrive();
        Worst(old, ref clock, 5, _ => Wall(), 5f);
        FitOut Late() => old.Step(new FitView(clock += 0.05, true, false, 5f, Wall(), 2, 0f, -0.155f, 0f, 14f));
        var late = Late();
        check("the planner a moment late: the brake stays on", late.StopIn is < 30f and > 29f);
        for (int i = 0; i < 25; i++) late = Late();
        check("still nothing new after a second: no brake, no wheel", late.Cap == null && late.StopIn == null && late.Steer == null);
        var off = new FitDrive();
        Worst(off, ref clock, 5, _ => Wall(), 5f);
        var gone = off.Step(new FitView(clock += 0.05, false, false, 5f, null, 9, 0f, -0.155f, 0f, 14f));
        check("switched off: no brake, at once", gone.Cap == null && gone.StopIn == null && gone.Steer == null);
        check("an old wish is no wish", !new Wish(10, 0f, null, 1f, "").Fresh(10.5));

        var trust = new SceneTrust();
        var truckBox = new Box(new(0, 0), new(0, -1), 3f, 1.27f);
        var ghost = Posts((0, 0, 0.3f));
        string? said = null;
        for (int i = 0; i < 10; i++) said ??= trust.Step(ghost, truckBox, 0f, 5f, false);
        check("driving through something solid: the scan has no say here", !trust.Good && said != null);
        trust.Step(ghost, truckBox with { Centre = new(300, 0) }, 0f, 5f, false);
        check("and does again further on", trust.Good);
        var real = new SceneTrust();
        for (int i = 0; i < 10; i++) real.Step(ghost, truckBox, 0f, 5f, true);
        for (int i = 0; i < 10; i++) real.Step(ghost, truckBox, 0f, 0.4f, false);
        check("a real hit, or standing against it, is no reason", real.Good);
    }
}
