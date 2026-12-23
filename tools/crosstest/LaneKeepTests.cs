using System.Numerics;
using CrossTraffic;

static class LaneKeepTests
{
    // Truck on a lane: x along, y right. The lane bends with radius R (right positive, 0 = straight).
    // The truck's curvature follows gain*steer with a 0.5 s lag.
    static (float MaxOff, float EndOff, float Overshoot, LaneKeep.State End, bool Aborted) Sim(float start, float radius, float plantGain,
        float knownGain = -0.13f, float speed = 30f, double seconds = 14)
    {
        var k = new LaneKeep();
        var noise = new Random(7);
        var delay = new Queue<float>(Enumerable.Repeat(0f, 2)); // 0.2 s more lag on top of the 0.5 s
        double x = 0, y = start, psi = 0, kappa = 0;
        float maxOff = 0, overshoot = 0, endOff = 0; bool aborted = false;
        float laneK = radius == 0 ? 0 : 1 / radius;
        for (double t = 0; t < seconds; t += 0.1)
        {
            // Lane centre: y_l(x) = laneK*x^2/2 (small angle), heading laneK*x.
            // Exact circle: centre (0, R), right bends positive.
            double lanePsi; float off;
            if (radius == 0) { lanePsi = 0; off = (float)y; }
            else
            {
                double R = radius, dist = Math.Sqrt(x * x + (y - R) * (y - R));
                off = (float)(Math.Sign(R) * (Math.Abs(R) - dist));
                lanePsi = R > 0 ? Math.Atan2(x, R - y) : -Math.Atan2(x, y - R);
            }
            float L = LaneKeep.Lookahead(speed);
            double tx = x + L, ty = laneK * tx * tx / 2;
            double dx = tx - x, dy = ty - y;
            float along = (float)(dx * Math.Cos(psi) + dy * Math.Sin(psi)), side = (float)(-dx * Math.Sin(psi) + dy * Math.Cos(psi));
            // Measured turn rate jitters like the game's: about 0.002 per metre.
            float measured = (float)kappa + (float)(noise.NextDouble() + noise.NextDouble() + noise.NextDouble() - 1.5) * (Environment.GetEnvironmentVariable("LKNOISE") == "0" ? 0f : 0.004f);
            var o = k.Step(new KeepView(t + 1, true, true, false, 1, speed, off, (float)(lanePsi - psi), laneK, 500, measured, knownGain));
            if (o.Note?.Contains("wrong way") == true) aborted = true;
            if (o.Note != null && Environment.GetEnvironmentVariable("LKDEBUG") == "1") Console.WriteLine($"  t={t:F2} off={off:F2} {o.Note}");
            delay.Enqueue(o.Steer ?? 0f);
            float s = delay.Dequeue();
            kappa += (plantGain * s - kappa) * 0.1 / 0.5;
            psi += kappa * speed * 0.1;
            x += speed * 0.1 * Math.Cos(psi); y += speed * 0.1 * Math.Sin(psi);
            if (k.Now == LaneKeep.State.On || o.Steer is > 0.001f or < -0.001f) maxOff = MathF.Max(maxOff, MathF.Abs(off));
            if (Math.Sign(off) != Math.Sign(start) && start != 0) overshoot = MathF.Max(overshoot, MathF.Abs(off));
            endOff = off;
        }
        return (maxOff, endOff, overshoot, k.Now, aborted);
    }

    // Drives lane keep along a real line, looked up as the plugin does it. True when still following at the end.
    static (float Worst, bool Followed) Corner(Vector3[] line, float speed, bool hold = true, double yaw = 0)
    {
        var k = new LaneKeep(); var held = new HeldLine();
        Vector3 at = line[0]; double kappa = 0; float worst = 0, steer = 0;
        held.Pick(LanePath.Follow([line], at, new(0, 0, -1), 220f), false, 0, at, new(0, 0, -1), speed);
        for (double t = 1; t < 60; t += 0.05)
        {
            var f = new Vector3((float)Math.Sin(yaw), 0, -(float)Math.Cos(yaw));
            var lane = held.Pick(LanePath.Follow([line], at, f, 220f), hold, 0, at, f, speed);
            var s = LaneSight.Of(lane, at, f, speed);
            if (s.Left < 8f && lane != null) return (worst, k.Now == LaneKeep.State.On);
            var o = k.Step(new KeepView(t, true, true, false, t, speed, s.Offset, s.Heading, s.Bend, s.Left, (float)kappa, -0.16f, steer));
            if (o.Note?.Contains("stopped") == true) return (MathF.Max(worst, LanePath.ToLine(line, at)), false);
            steer = o.Steer ?? 0f;
            kappa += (-0.16 * steer - kappa) * 0.05 / 0.3;     // measured: the truck answers in about 0.3 s
            yaw += kappa * speed * 0.05;
            at += f * speed * 0.05f;
            worst = MathF.Max(worst, LanePath.ToLine(line, at));
        }
        return (worst, false);
    }

    public static void Run(Action<string, bool> check)
    {
        var a = Sim(1f, 0, -0.13f);
        check($"lanekeep: 1 m off on a straight comes back (end {a.EndOff:F2}, overshoot {a.Overshoot:F2})", MathF.Abs(a.EndOff) < 0.2f && a.Overshoot < 0.45f && a.End == LaneKeep.State.On);
        var b = Sim(0f, 1000f, -0.13f);
        check($"lanekeep: tracks a 1000 m bend (worst {b.MaxOff:F2} m)", b.MaxOff < 0.6f && b.End == LaneKeep.State.On);
        var c = Sim(0f, -800f, -0.10f);
        check($"lanekeep: softer truck at speed still tracks (worst {c.MaxOff:F2} m)", c.MaxOff < 1.0f && c.End == LaneKeep.State.On);
        var sharp = Sim(0.5f, 350f, -0.13f, speed: 22f);
        check($"lanekeep: tighter bend at 80 km/h, no false alarm (worst {sharp.MaxOff:F2})", sharp.End == LaneKeep.State.On && sharp.MaxOff < 1f);
        // 15 Dec 20:24: route lost at 17 km/h in a small street, the bend needed more than the 0.25 it was allowed.
        var small = Sim(0f, 22f, -0.104f, knownGain: -0.104f, speed: 4.7f, seconds: 9);
        check($"lanekeep: a 22 m bend at 17 km/h, needs ~0.44 steering: tracks it (worst {small.MaxOff:F2} m)", small.End == LaneKeep.State.On && small.MaxOff < 1.2f && !small.Aborted);
        check("lanekeep: steering allowed: 0.7 at 17 km/h, then about 5 m/s² sideways, also at 168 km/h",
              LaneKeep.SteerLimit(4.7f, -0.104f) > 0.69f && MathF.Abs(LaneKeep.SteerLimit(14f, -0.12f) - 0.21f) < 0.01f
              && LaneKeep.SteerLimit(28f, -0.124f) < 0.06f && LaneKeep.SteerLimit(46.6f, -0.075f) * 0.075f * 46.6f * 46.6f < 5.2f);
        var d = Sim(0.8f, 600f, +0.13f);
        check($"lanekeep: wrong sign: lets go before 3 m (worst {d.MaxOff:F2}, wrong-way check {d.Aborted})", d.End != LaneKeep.State.On && d.MaxOff < 3f);

        // Never engages without a learned gain, with the route there, or far off the lane.
        var k = new LaneKeep();
        check("lanekeep: no gain learned, stays off", k.Step(new KeepView(1, true, true, false, 1, 30, 0, 0, 0f, 500, 0, null)).Steer == null);
        check("lanekeep: route there, stays off", k.Step(new KeepView(1, true, true, true, 0, 30, 0, 0, 0f, 500, 0, -0.13f)).Steer == null);
        check("lanekeep: 3 m off the lane, stays off", k.Step(new KeepView(1, true, true, false, 1, 30, 3f, 0, 0f, 500, 0, -0.13f)).Steer == null);
        check("lanekeep: route gone over 2 minutes, stays off", k.Step(new KeepView(1, true, true, false, 130, 30, 0, 0, 0f, 500, 0, -0.13f)).Steer == null);
        check("lanekeep: lane mode off, stays off", k.Step(new KeepView(1, true, false, false, 1, 30, 0, 0, 0f, 500, 0, -0.13f)).Steer == null);

        // You switch the assists off mid-way: one 0 at once, nothing after.
        var off2 = new LaneKeep();
        off2.Step(new KeepView(1, true, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f));
        for (double t = 1.05; t < 2; t += 0.05) off2.Step(new KeepView(t, true, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f));
        var let = off2.Step(new KeepView(2, false, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f));
        check("lanekeep: assists off: a single 0 at once", let.Steer == 0f && off2.Now == LaneKeep.State.Off);
        check("lanekeep: assists off: then nothing", off2.Step(new KeepView(2.05, false, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f)).Steer == null);

        // Lane lines end (unknown junction): eases back to 0 and sends a last 0.
        var e = new LaneKeep();
        e.Step(new KeepView(1, true, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f));
        for (double t = 1.05; t < 2; t += 0.05) e.Step(new KeepView(t, true, true, false, 1, 30, 0, 0, 0.002f, 500, 0, -0.13f));
        var first = e.Step(new KeepView(2, true, true, false, 1, 30, 0, 0, 0.002f, 10, 0, -0.13f));
        check("lanekeep: lane ends: calls you", first.Panel!.StartsWith("STEER YOURSELF") && first.Note != null);
        float? lastSteer = first.Steer;
        for (double t = 2.05; t < 4 && e.Now != LaneKeep.State.Off; t += 0.05) lastSteer = e.Step(new KeepView(t, true, true, false, 1, 30, 0, 0, 0.002f, 10, 0, -0.13f)).Steer;
        check($"lanekeep: eased to a last 0 ({lastSteer})", e.Now == LaneKeep.State.Off && lastSteer == 0f);
        check("lanekeep: not again until the route is back", e.Step(new KeepView(4.1, true, true, false, 1, 30, 0, 0, 0f, 500, 0, -0.13f)).Steer == null);
        // Route still gone, 4 s after giving up and the lane there again: it tries again (twice), not waiting for the route.
        var again = e.Step(new KeepView(6.2, true, true, false, 5, 30, 0, 0, 0f, 500, 0, -0.13f));
        check("lanekeep: gave up, route still gone: tries again after 4 s", again.Steer != null && e.Now == LaneKeep.State.On);
        e.Reset();
        e.Step(new KeepView(4.2, true, true, true, 0, 30, 0, 0, 0f, 500, 0, -0.13f));
        check("lanekeep: route back then gone again: may help again", e.Step(new KeepView(4.3, true, true, false, 0.1, 30, 0, 0, 0f, 500, 0, -0.13f)).Steer != null);

        // 19 Dec 07:32:34, 07:32:48 and 12:58:00: "truck turning the wrong way" was the truck backing up.
        var rev = new LaneKeep();
        rev.Step(new KeepView(1, true, true, false, 1, 6, 0, 0, 0f, 500, 0, -0.13f));
        var backing = rev.Step(new KeepView(1.1, true, true, false, 1, -3, 0, 0, 0f, 500, 0, -0.13f));
        check("lanekeep: reversing: lets go, wheel to 0", rev.Now == LaneKeep.State.Off && backing.Steer == 0f && backing.Note!.Contains("reversing"));
        check("lanekeep: driving on after that: follows again", rev.Step(new KeepView(3, true, true, false, 3, 6, 0, 0, 0f, 500, 0, -0.13f)).Steer != null);

        // Takes over from where the wheel is, not from straight ahead, within what the speed allows.
        var bent = new LaneKeep().Step(new KeepView(1, true, true, false, 0.1, 5.5f, 0.2f, 0, -0.05f, 100, -0.05f, -0.16f, 0.38f));
        check($"lanekeep: route lost mid-bend, wheel at 0.38: starts from there ({bent.Steer:F2})", bent.Steer > 0.3f);
        var jerk = new LaneKeep().Step(new KeepView(1, true, true, false, 0.1, 46.6f, 0, 0, 0f, 500, 0, -0.075f, -0.38f));
        check($"lanekeep: taking over a jerk at 168 km/h does not keep it ({jerk.Steer:F3})", MathF.Abs(jerk.Steer!.Value) < 0.04f);

        // The route comes back for 0.2 s only (20 Dec 14:24:47.8): it keeps steering through it.
        var fl = new LaneKeep();
        bool through = true;
        for (int i = 0; i <= 20; i++) through &= fl.Step(new KeepView(1 + i * 0.05, true, true, i is >= 10 and < 14, 0.1, 46f, 0, 0, 0f, 500, 0, -0.075f)).Steer != null;
        check("lanekeep: route flickers back for 0.2 s: keeps the wheel", through && fl.Now == LaneKeep.State.On);
        for (int i = 0; i <= 10; i++) fl.Step(new KeepView(2.1 + i * 0.05, true, true, true, 0, 46f, 0, 0, 0f, 500, 0, -0.075f));
        check("lanekeep: route back to stay: hands over within half a second", fl.Now == LaneKeep.State.Off);

        // The line itself. North is -Z, right is +X. Two lanes side by side, truck on the left one.
        Vector3[] Straight(float x) => Enumerable.Range(0, 40).Select(i => new Vector3(x, 0, -5f * i)).ToArray();
        Vector3 ahead = new(0, 0, -1);
        var left = LanePath.Follow([Straight(0)], new(0, 0, 0), ahead, 150f)!;
        var beside = LanePath.Follow([Straight(3.5f)], new(3.5f, 0, 0), ahead, 150f)!;
        var held = new HeldLine();
        held.Pick(left, false, 0, new(0, 0, 0), ahead, 6f);
        Vector3 at = new(0.2f, 0, -10);
        check("green line: route gone and no line found for a moment: keeps the one it was on", LaneSight.Of(held.Pick(null, true, 0, at, ahead, 6f), at, ahead, 6f).Offset is > 0.1f and < 0.3f);
        check("green line: route gone and the look-up jumps to the lane beside: stays on its own", MathF.Abs(LaneSight.Of(held.Pick(beside, true, 0, at, ahead, 6f), at, ahead, 6f).Offset) < 0.3f);
        check("green line: your indicator asks for the lane beside: takes it", held.Pick(beside, true, 1, at, ahead, 6f) == beside);
        held.Pick(left, false, 0, new(0, 0, 0), ahead, 6f);
        check("green line: really left the lane: looks for another", held.Pick(beside, true, 0, new(3.4f, 0, -10), ahead, 6f) == beside);
        held.Pick(left, false, 0, new(0, 0, 0), ahead, 6f);
        check("green line: route there: always the fresh one", held.Pick(beside, false, 0, at, ahead, 6f) == beside && held.Pick(null, false, 0, at, ahead, 6f) == null);

        // A right turn of 12 m radius in a small street at 17 km/h, with the line gone whenever the truck is over 1.4 m or 14 degrees off it.
        foreach (float radius in new[] { 12f, 20f })
        {
            var corner = new List<Vector3>();
            for (int i = 0; i <= 10; i++) corner.Add(new Vector3(0, 0, -3f * i));
            for (int i = 1; i <= 12; i++) { float w = i * MathF.PI / 24; corner.Add(new Vector3(radius - radius * MathF.Cos(w), 0, -30f - radius * MathF.Sin(w))); }
            for (int i = 1; i <= 12; i++) corner.Add(corner[22] + new Vector3(3f * i, 0, 0));
            var (worst, end) = Corner(corner.ToArray(), 4.7f);
            check($"green line: a {radius} m corner at 17 km/h is followed to the end (worst {worst:F2} m)", end && worst < 1.5f);
        }

        // Route lost while the truck points 17 degrees off its lane (a lane change, a bend): no line is found at that angle.
        var (off17, on17) = Corner(Straight(0), 6f, true, 0.3);
        check($"green line: route lost 17 degrees askew: brings it back into the lane (worst {off17:F2} m)", on17 && off17 < 2f);
        check("green line: the same without holding the line (as before 21 Dec): never followed", !Corner(Straight(0), 6f, false, 0.3).Followed);

        // Longer than 30 s: only while it is well on the line, and never over 2 minutes.
        LaneKeep Long(float off, double secs)
        {
            var lk = new LaneKeep();
            for (double t = 1; t < 1 + secs; t += 0.1) lk.Step(new KeepView(t, true, true, false, t - 1, 10f, off, 0, 0f, 500, 0, -0.13f));
            return lk;
        }
        check("lanekeep: 60 s on the line: still following", Long(0.2f, 60).Now == LaneKeep.State.On);
        check("lanekeep: 31 s and 1.5 m off: stops", Long(1.5f, 30.3).Now != LaneKeep.State.On);
        check("lanekeep: over 2 minutes: stops", Long(0.2f, 121).Now != LaneKeep.State.On);

        // Learner: sign and size from what lane assist sends.
        var l = new SteerLearner();
        check("learner: knows nothing at first", l.GainAt(30) == null);
        var rnd = new Random(1);
        for (double t = 0; t < 40; t += 0.05)
        {
            float s = 0.05f * MathF.Sin((float)t * 0.7f) + (float)(rnd.NextDouble() - 0.5) * 0.01f;
            l.Sent(t, s);
            float sThen = 0.05f * MathF.Sin((float)(t - 0.6) * 0.7f);
            l.Seen(t, -0.13f * sThen + (float)(rnd.NextDouble() - 0.5) * 0.0005f, 30);
        }
        check($"learner: finds -0.13 ({l.GainAt(30)})", l.GainAt(30) is { } g && MathF.Abs(g + 0.13f) < 0.02f);
    }
}
