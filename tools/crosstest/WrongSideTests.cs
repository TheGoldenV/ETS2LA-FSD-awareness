using CrossTraffic;

static class WrongSideTests
{
    // Walking-pace truck over a straight lane: x along, y right of the lane's middle. A car facing it stands ahead on the
    // same line it started on. Reversing is done for us, as the recovery would.
    static (float EndOff, float MaxRight, float Closest, WrongSide.Phase End, float Backed, float FirstSteer, string Notes, bool Signalled)
        Sim(float start, float gap, float gain = -0.13f, double seconds = 60)
    {
        var w = new WrongSide();
        double x = 0, y = start, psi = 0, kappa = 0, speed = 0;
        float carX = gap + 2.25f, carY = start;
        float maxRight = -99, closest = 99, backed = 0, backLeft = 0, first = 0; string notes = ""; bool signalled = false;
        for (double t = 0; t < seconds; t += 0.05)
        {
            double fx = Math.Cos(psi), fy = Math.Sin(psi);
            double dx = carX - x, dy = carY - y;
            var cars = new List<Near> { new((float)(dx * fx + dy * fy), (float)(-dx * fy + dy * fx), 0f, 4.5f, true) };
            var o = w.Step(new WrongView(t, true, true, false, false, (float)speed, 1, gain, (float)y, (float)psi, false, 16f,
                                         (float)x, (float)y, cars, backLeft > 0));
            if (o.Note != null) notes += o.Note + " | ";
            signalled |= o.Signal;
            if (o.BackUp > 0) backLeft = o.BackUp;
            if (backLeft > 0) { float step = MathF.Min(backLeft, 0.05f); x -= step; backLeft -= step; backed += step; continue; }
            if (o.Steer is float s && first == 0 && s != 0) first = s;
            double accel = o.Owns ? (o.Throttle > 0 ? o.Throttle * 2.0 - 0.15 : -0.15) - o.Brake * 5 : -3;
            speed = Math.Max(0, speed + accel * 0.05);
            kappa += (gain * (o.Steer ?? 0f) - kappa) * 0.05 / 0.3;
            psi += kappa * speed * 0.05;
            x += speed * 0.05 * Math.Cos(psi); y += speed * 0.05 * Math.Sin(psi);
            maxRight = MathF.Max(maxRight, (float)y);
            // Front bumper to the other car's box.
            for (float side = -1.25f; side <= 1.25f; side += 0.625f)
            {
                double px = x - Math.Sin(psi) * side, py = y + Math.Cos(psi) * side;
                double cx = Math.Max(Math.Abs(px - carX) - 2.25, 0), cy = Math.Max(Math.Abs(py - carY) - 1.25, 0);
                closest = MathF.Min(closest, (float)Math.Sqrt(cx * cx + cy * cy));
            }
            if (w.Now == WrongSide.Phase.Idle && notes.Contains("back in your lane")) break;
        }
        return ((float)y, maxRight, closest, w.Now, backed, first, notes, signalled);
    }

    public static void Run(Action<string, bool> check)
    {
        var far = Sim(-3.5f, 9f);
        check($"wrong side: room ahead: ends in your lane (at {far.EndOff:F2} m), no backing", MathF.Abs(far.EndOff) < 0.6f && far.Backed == 0 && far.Notes.Contains("back in your lane"));
        check($"wrong side: never past {far.MaxRight:F2} m right of the middle, never nearer than {far.Closest:F2} m to the car", far.MaxRight < 1.2f && far.Closest > 0.2f);
        check($"wrong side: turns hard right (first steer {far.FirstSteer:F2}) and indicates", far.FirstSteer < 0 && far.Signalled);
        var tight = Sim(-3.5f, 0.9f);
        check($"wrong side: car 0.9 m ahead: backs {tight.Backed:F1} m first", tight.Backed is > 2f and <= 9f);
        check($"wrong side: then gets back in (at {tight.EndOff:F2} m, nearest {tight.Closest:F2} m)", MathF.Abs(tight.EndOff) < 0.6f && tight.Closest > 0.2f && tight.MaxRight < 1.2f);
        var half = Sim(-2.2f, 6f, -0.18f);
        check($"wrong side: half over, livelier steering: in lane (at {half.EndOff:F2} m, right {half.MaxRight:F2})", MathF.Abs(half.EndOff) < 0.6f && half.MaxRight < 1.2f && half.Closest > 0.15f);

        var car = new List<Near> { new(8f, 0f, 0f, 4.5f, true) };
        WrongView V(double now, float speed = 0f, float? off = -3.5f, bool you = false, IReadOnlyList<Near>? cars = null, bool allowed = true, bool damage = false) =>
            new(now, true, allowed, false, you, speed, 1, -0.13f, off, 0f, damage, 16f, 0f, 0f, cars ?? car);

        bool Fires(WrongView v)
        {
            var w = new WrongSide();
            for (double t = 0; t < 15; t += 0.1) if (w.Step(v with { Now = t }).Owns) return true;
            return w.Now != WrongSide.Phase.Idle;
        }
        check("wrong side: stopped, over, facing a car: acts after 10 s", Fires(V(0)));
        var soon = new WrongSide();
        bool early = false;
        for (double t = 0; t < 9.5; t += 0.1) early |= soon.Step(V(t)).Owns;
        check("wrong side: not before 10 s", !early && soon.Status.Contains("pulling right in"));
        check("wrong side: not while moving", !Fires(V(0, speed: 3f)));
        check("wrong side: not in your own lane", !Fires(V(0, off: -0.5f)) && !Fires(V(0, off: null)));
        check("wrong side: not while you act, not with assists off", !Fires(V(0, you: true)) && !Fires(V(0, allowed: false)));
        check("wrong side: not for a car going your way", !Fires(V(0, cars: new List<Near> { new(8f, 0f, 0f, 4.5f, false) })));
        check("wrong side: not with something coming up on the right", !Fires(V(0, cars: new List<Near> { car[0], new(-20f, 3.5f, 8f, 4.5f, false) })));
        check("wrong side: not with something beside you on the right", !Fires(V(0, cars: new List<Near> { car[0], new(-6f, 3.5f, 0f, 13f, false) })));
        check("wrong side: cars too long across the way back: waits, touches nothing", !Fires(V(0, cars: new List<Near> { car[0], new(4f, 3.5f, 0f, 30f, true) })));
        var none = new WrongSide();
        WrongOut no1 = default;
        for (double t = 0; t < 10.5; t += 0.1) { var o = none.Step(V(t, cars: new List<Near> { new(8f, 0f, 0f, 4.5f, true), new(14f, -1f, 0f, 25f, true) })); if (o.Owns || o.BackUp > 0) no1 = o; }
        check("wrong side: a car right on the bumper: backs before turning", Sim(-3.5f, 0.3f) is { Backed: > 3f });
        var clear = new List<Near> { new(13f, 0f, 0f, 4.5f, true) };

        var u = new WrongSide();
        for (double t = 0; t < 10.5; t += 0.1) u.Step(V(t, cars: clear));
        check("wrong side: pulling", u.Now == WrongSide.Phase.Pulling);
        var let = u.Step(V(10.6, you: true, cars: clear));
        check("wrong side: you take over: one 0 for the wheel, nothing owned", !let.Owns && let.Steer == 0f && u.Now == WrongSide.Phase.Idle);
        bool back = false;
        for (double t = 10.7; t < 40; t += 0.1) back |= u.Step(V(t, cars: clear)).Owns;
        check("wrong side: leaves it to you for 30 s after you take over", !back);
        for (double t = 40; t < 52; t += 0.1) back |= u.Step(V(t, cars: clear)).Owns;
        check("wrong side: still stuck 40 s later with nobody touching it: tries again", back);

        var d = new WrongSide();
        for (double t = 0; t < 10.5; t += 0.1) d.Step(V(t, cars: clear));
        var hit = d.Step(V(10.6, damage: true, cars: clear));
        check("wrong side: damage while pulling: holds with the brake and calls", hit.Owns && hit.Brake > 0 && hit.Throttle == 0 && d.Now == WrongSide.Phase.Held);
        var stuck = new WrongSide();
        WrongOut last = default;
        for (double t = 0; t < 22; t += 0.1) last = stuck.Step(V(t, cars: clear));
        check("wrong side: commanded but not moving: gives up and holds", stuck.Now == WrongSide.Phase.Held && last.Brake > 0 && last.Panel!.Contains("not moving"));

        // Facing north-east: a truck pointing 20 degrees right of the lane, 3 m left of it.
        var go = System.Numerics.Vector2.Normalize(new(1f, -1f));
        var toRight = new System.Numerics.Vector2(-go.Y, go.X);
        float a = 20f * MathF.PI / 180f;
        var nose = go * MathF.Cos(a) + toRight * MathF.Sin(a);
        check("wrong side: pointing right reads positive, left of the lane reads negative",
              MathF.Abs(WrongSide.HeadingOff(nose, go) - a) < 0.01f
              && MathF.Abs(WrongSide.OffsetFrom(new(10f - 3f * toRight.X, 5f - 3f * toRight.Y), new(10f, 5f), go) + 3f) < 0.01f);
        var lanes = new List<System.Numerics.Vector3[]> { new[] { new System.Numerics.Vector3(0, 0, 0), new System.Numerics.Vector3(100, 0, 0) } };
        var path = LanePath.Follow(lanes, new(10, 0, 0), new(1, 0, 0), 60f);
        check("wrong side: the stored lane reads the same way (3 m left of an eastbound lane)",
              path != null && path.Locate(new(20, 0, -3f)) is { } at && MathF.Abs(at.Side + 3f) < 0.01f);

        var fold = new Recovery();
        fold.BackUp(0, 6f);
        fold.Step(new Stuck(0, true, 0, 1, false, default, false, false, false, 0, true, 20, false));
        fold.Step(new Stuck(1.5, true, 0, 1, false, default, false, false, false, 0, true, 20, false));
        fold.Step(new Stuck(2, true, 0, -1, false, default, false, false, false, 0, true, 20, false));
        var bent = fold.Step(new Stuck(2.5, true, -0.5f, -1, false, default, false, false, false, 0, false, 20, false));
        check("wrong side: trailer starts folding while backing: stops and goes back to drive", fold.Now == Recovery.Phase.ToDrive && bent.Note!.Contains("folding"));

        var rec = new Recovery();
        rec.BackUp(0, 4f);
        var r1 = rec.Step(new Stuck(0, true, 0, 1, false, default, false, false, false, 0, true, 20, false));
        var r2 = rec.Step(new Stuck(1.5, true, 0, 1, false, default, false, false, false, 0, true, 20, false));
        check("wrong side: backing off uses the recovery's checks and says so", r1.Panel == "WRONG SIDE: stopping" && r2.Reverse && rec.Now == Recovery.Phase.Shifting);
        var no = new Recovery();
        no.BackUp(0, 4f);
        no.Step(new Stuck(0, true, 0, 1, false, default, false, false, false, 0, true, 5, false));
        var r3 = no.Step(new Stuck(1.5, true, 0, 1, false, default, false, false, false, 0, true, 5, false));
        check("wrong side: no room behind: holds instead of reversing", no.Now == Recovery.Phase.Held && !r3.Reverse && r3.Panel!.StartsWith("STOPPED, WRONG SIDE"));
    }
}
