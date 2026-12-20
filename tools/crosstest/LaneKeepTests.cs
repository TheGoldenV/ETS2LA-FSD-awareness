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
        check("lanekeep: steering allowed: 0.7 at 17 km/h, 0.25 from 50 km/h",
              LaneKeep.SteerLimit(4.7f, -0.104f) > 0.69f && MathF.Abs(LaneKeep.SteerLimit(14f, -0.12f) - 0.25f) < 0.01f && MathF.Abs(LaneKeep.SteerLimit(28f, -0.124f) - 0.25f) < 0.01f);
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
