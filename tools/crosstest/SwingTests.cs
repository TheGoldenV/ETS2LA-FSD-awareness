using System.Numerics;
using CrossTraffic;

/// <summary>Following the green line with a trailer, smoothly, and getting back to it. The line is the filling station's of 21 Dec 23:49.</summary>
static class SwingTests
{
    static readonly float[] Station = { -290.1f, 12385.5f, -294.0f, 12382.7f, -298.0f, 12380.0f, -302.0f, 12377.3f, -303.7f, 12376.2f, -305.4f, 12375.1f, -307.0f, 12374.0f, -308.7f, 12372.9f, -312.6f, 12370.5f, -316.7f, 12368.3f, -320.9f, 12366.3f, -325.2f, 12364.6f, -325.7f, 12364.5f, -328.0f, 12363.3f, -330.0f, 12361.7f, -331.4f, 12360.2f, -332.7f, 12358.5f, -333.7f, 12356.7f, -334.5f, 12354.8f, -334.9f, 12352.7f, -335.2f, 12350.7f, -335.5f, 12348.6f, -335.7f, 12346.6f, -335.8f, 12344.5f, -335.9f, 12342.4f, -336.0f, 12340.4f, -336.1f, 12338.3f, -336.2f, 12336.2f, -336.3f, 12334.1f, -336.5f, 12332.1f, -336.7f, 12330.0f, -337.0f, 12328.0f, -337.3f, 12326.0f, -337.6f, 12324.0f, -337.9f, 12322.0f, -338.3f, 12320.0f, -338.7f, 12318.0f, -339.1f, 12316.0f, -339.6f, 12314.0f, -340.2f, 12312.1f, -340.7f, 12309.8f, -341.2f, 12307.5f, -341.7f, 12305.2f, -342.2f, 12303.0f, -342.9f, 12300.7f, -343.8f, 12298.6f, -344.9f, 12296.6f, -346.1f, 12294.7f, -347.4f, 12292.9f, -348.9f, 12291.3f, -350.6f, 12289.9f, -352.6f, 12288.5f, -354.7f, 12287.3f, -356.9f, 12286.2f, -359.1f, 12285.3f, -361.0f, 12284.6f, -362.9f, 12283.9f, -364.8f, 12283.2f, -366.7f, 12282.5f, -368.6f, 12281.8f, -370.5f, 12281.1f, -372.4f, 12280.4f, -374.3f, 12279.6f, -376.2f, 12278.9f, -378.1f, 12278.2f, -380.0f, 12277.5f, -381.9f, 12276.9f, -383.8f, 12276.2f, -385.7f, 12275.5f, -387.6f, 12274.9f, -389.5f, 12274.2f, -391.5f, 12273.5f, -393.4f, 12272.9f, -395.3f, 12272.2f, -397.2f, 12271.5f, -399.1f, 12270.8f, -400.9f, 12270.0f, -402.8f, 12269.2f, -404.6f, 12268.3f, -406.4f, 12267.4f, -408.2f, 12266.4f };
    static LanePath Line(IEnumerable<Vector3> p)
    {
        var a = p.ToArray(); var d = a[1] - a[0];
        return LanePath.Follow([a], a[0], Vector3.Normalize(d), 400f)!;
    }
    static Vector3[] Arc(double x, double z, double way, double radius, double turn, double piece)
    {
        double w = way * Math.PI / 180, side = Math.Sign(turn), t = Math.Abs(turn) * Math.PI / 180, cx = x + side * radius * Math.Cos(w), cz = z + side * radius * Math.Sin(w);
        int n = Math.Max(1, (int)(radius * t / piece));
        return Enumerable.Range(0, n + 1).Select(i => { double a = w + side * t * i / n; return new Vector3((float)(cx - side * radius * Math.Cos(a)), 0, (float)(cz - side * radius * Math.Sin(a))); }).ToArray();
    }

    record Result(float Front, float Trailer, float FirstSteer, float EndOff, float Reversals, float Meters, bool On, float Ms, float Start);

    // The truck: 0.16 per unit of wheel, 0.3 s late. Bumper 4.8 m ahead of the drive axle, trailer axles 8 m behind the hitch.
    static Result Drive(LanePath lane, Vector2 bumper, double yaw, double trailerYaw, float speed, bool planned, double seconds, float tow = 8f, int trailers = 1, bool standing = false, bool cut = false, bool nose = true, float gain = -0.16f)
    {
        var whole = lane; var raw = lane.Points.ToArray();
        var k = new LaneKeep(); var s = new Swing(); var rnd = new Random(5);
        Vector2 Dir(double a) => new((float)Math.Sin(a), -(float)Math.Cos(a));
        Vector2 axle = bumper - Dir(yaw) * 4.8f; var tows = new Vector2[trailers];
        Vector2 h0 = axle + Dir(yaw) * 0.6f; for (int i = 0; i < trailers; i++) { tows[i] = h0 - Dir(trailerYaw) * tow; h0 = tows[i] - Dir(trailerYaw) * 1f; }
        double kappa = 0; float startTrailer = 0, steer = 0, front = 0, trailer = 0, first = 0, lastMove = 0, top = 0, off = 0, v = standing ? 0f : speed, gone = 0; int rev = 0; double ms = 0;
        for (double t = 1; t < seconds; t += 0.1)
        {
            var f = Dir(yaw); bumper = axle + f * 4.8f; var b3 = new Vector3(bumper.X, 0, bumper.Y); var f3 = new Vector3(f.X, 0, f.Y);
            // As in the game: the line is looked up again every tick and starts at the front.
            if (cut) { lane = LanePath.Follow([raw], b3, f3, 200f) ?? lane; s.Passed(lane, b3); }
            var sight = LaneSight.Of(lane, b3, f3, v); off = sight.Offset;
            if (sight.Left < MathF.Max(14f, 2.5f * v) || off > 90f) break;
            var clock = System.Diagnostics.Stopwatch.StartNew();
            var plan = planned ? s.Plan(lane, new SwingView(bumper, f, v, -0.16f * steer, 4.8f, 0.6f, tows.Select(x => new Tow(x, tow, 1f)).ToList(), MathF.Min(0.15f, 2.5f / MathF.Max(v * v, 1f)), LaneKeep.RateAt(v) * 0.16f)) : null;
            ms = Math.Max(ms, t > 2 ? clock.Elapsed.TotalMilliseconds : 0);
            var o = k.Step(new KeepView(t, true, true, false, 1, v, off, sight.Heading - (nose ? 4.8f * sight.Bend : 0f) + (float)(rnd.NextDouble() - 0.5) * 0.004f, sight.Bend, sight.Left, (float)kappa, gain, steer, plan?.Curvature, true, !planned));
            float was = steer; steer = o.Steer ?? steer;
            if (t < 1.75) first = steer;
            float move = steer - was;
            // A reversal: the wheel comes back by more than a hundredth from where it had got to.
            if (lastMove == 0) lastMove = move >= 0 ? 1 : -1;
            top = lastMove > 0 ? MathF.Max(top, steer) : MathF.Min(top, steer);
            if ((top - steer) * lastMove > 0.01f) { rev++; lastMove = -lastMove; top = steer; }
            front = MathF.Max(front, MathF.Abs(off));
            for (int n = 0; n < 5; n++)
            {
                if (standing && k.Now == LaneKeep.State.On) v = MathF.Min(speed, v + 0.02f);
                kappa += (-0.16 * steer - kappa) * 0.02 / 0.25; yaw += kappa * v * 0.02; axle += Dir(yaw) * v * 0.02f; gone += v * 0.02f;
                Vector2 h = axle + Dir(yaw) * 0.6f; for (int i = 0; i < trailers; i++) { var back = Vector2.Normalize(tows[i] - h); tows[i] = h + back * tow; h = tows[i] + back * 1f; }
            }
            if (trailers == 0) continue;
            var at = LaneSight.Of(whole, new Vector3(tows[^1].X, 0, tows[^1].Y), f3, v).Offset;
            if (t < 1.05) startTrailer = MathF.Abs(at);
            if (at < 90f && whole.Locate(new Vector3(tows[^1].X, 0, tows[^1].Y))!.Value.Along > 0.5f) trailer = MathF.Max(trailer, MathF.Abs(at));
        }
        return new(front, trailer, first, off, rev, gone, k.Now == LaneKeep.State.On, (float)ms, startTrailer);
    }

    public static void Run(Action<string, bool> check)
    {
        string S(Result r) => $"front {r.Front:F1}, trailer {r.Trailer:F1} m off, {r.Reversals} reversals in {r.Meters:F0} m, {r.Ms:F0} ms";
        var station = Line(Enumerable.Range(0, Station.Length / 2).Select(i => new Vector3(Station[2 * i], 0, Station[2 * i + 1])));
        var (p0, d0) = station.At(8f); double y0 = Math.Atan2(d0.X, -d0.Y);
        var old = Drive(station, p0, y0, y0, 4.5f, false, 60); var now = Drive(station, p0, y0, y0, 4.5f, true, 60);
        check($"swing: the station, front and trailer both near the line (before: {S(old)}; now: {S(now)})", now.On && now.Front < 2f && now.Trailer < 2f && now.Trailer < old.Trailer && now.Meters > 90f);

        var cutLine = Drive(station, p0, y0, y0, 4.5f, true, 60, cut: true);
        check($"swing: the station, the line starting at the front as in the game ({S(cutLine)})", cutLine.On && cutLine.Front < 2f && cutLine.Trailer < 2f && cutLine.Meters > 90f);

        // 23:49:12: standing 2.9 m left of the line, which bends left ahead, trailer still coming round.
        var from = station.Locate(new Vector3(-352.1f, 0, 12292.3f))!.Value;
        var back = Drive(station, new Vector2(-352.1f, 12292.3f), -41 * Math.PI / 180, -20 * Math.PI / 180, 3f, true, 30, standing: true);
        check($"swing: 23:49:12 {from.Side:F1} m off: steers right, to the line ({back.FirstSteer:F2}), and gets there ({back.EndOff:F1} m; trailer from {back.Start:F1}; {S(back)})", back.Trailer < back.Start + 0.5f && back.FirstSteer < -0.05f && MathF.Abs(back.EndOff) < 0.8f && back.On);

        // The line's direction and distance flicker: how much of it gets to the wheel, against the plain sum of before.
        var l = new LaneKeep(); var rn = new Random(3); double sent = 0, plain = 0; float before = 0, rawBefore = 0, none = 0;
        for (double t = 1; t < 21; t += 0.05)
        {
            float o = ((float)rn.NextDouble() - 0.5f) * 0.1f, h = ((float)rn.NextDouble() - 0.5f) * 0.02f;
            float st = l.Step(new KeepView(t, true, true, false, 1, 20f, o, h, 0f, 100f, 0f, -0.16f, before)).Steer ?? 0, raw = LaneKeep.Law(20f, o, h, 0f, ref none, 0.05) / -0.16f;
            sent += (st - before) * (st - before); plain += (raw - rawBefore) * (raw - rawBefore); (before, rawBefore) = (st, raw);
        }
        check($"smooth: flicker in the line reaches the wheel at {Math.Sqrt(sent / plain):P0} of before", Math.Sqrt(sent / plain) < 0.35);
        foreach (int side in new[] { 1, -1 })
        {
            var corner = Line(new[] { new Vector3(0, 0, 40), new Vector3(0, 0, 20), new Vector3(0, 0, 0) }.Concat(Arc(0, 0, 0, 13, 90 * side, 2)).Concat(new[] { new Vector3(side * 40, 0, -13), new Vector3(side * 90, 0, -13) }));
            var o1 = Drive(corner, new(0, 30), 0, 0, 4f, false, 60); var n1 = Drive(corner, new(0, 30), 0, 0, 4f, true, 60);
            check($"swing: sharp {(side > 0 ? "right" : "left")} street corner (before: {S(o1)}; now: {S(n1)})", n1.On && n1.Front < 2.2f && n1.Trailer < 2.4f && n1.Trailer < o1.Trailer - 0.5f && MathF.Abs(n1.EndOff) < 0.4f);
        }
        var two = Line(new[] { new Vector3(0, 0, 60), new Vector3(0, 0, 0) }.Concat(Arc(0, 0, 0, 25, 90, 3)).Concat(new[] { new Vector3(120, 0, -25) }));
        var dbl = Drive(two, new(0, 50), 0, 0, 5f, true, 60, 6f, 2); var bob = Drive(two, new(0, 50), 0, 0, 5f, true, 60, trailers: 0);
        check($"swing: two trailers round a 25 m bend ({S(dbl)}); none ({S(bob)})", dbl.On && dbl.Front < 1.8f && dbl.Trailer < 1.8f && bob.On && bob.Front < 0.8f);

        // Evenness.
        var gentle = Line(new[] { new Vector3(0, 0, 60), new Vector3(0, 0, 0) }.Concat(Arc(0, 0, 0, 60, 80, 4)).Concat(Arc(49.6, -59.1, 80, 60, -80, 4)));
        var calm = Drive(gentle, new(0.3f, 50), 0, 0, 8.3f, true, 60); var fast = Drive(Line(Arc(0, 0, 0, 260, 90, 4)), new(0.2f, 0), 0, 0, 20f, false, 60);
        check($"smooth: an S of 60 m bends at 30 km/h ({S(calm)})", calm.On && calm.Front < 1.2f && calm.Reversals < 14);
        check($"smooth: a 260 m bend at 72 km/h ({S(fast)})", fast.On && fast.Front < 0.8f && fast.Reversals < 10);

        // 21 Dec 23:58:02-14, the ramp: left bends of 120 and 85 m at 45 to 100 km/h, 1.4 m left of the line all the way.
        var ramp = Line(new[] { new Vector3(0, 0, 150), new Vector3(0, 0, 0) }.Concat(Arc(0, 0, 0, 120, -110, 4)));
        var r0 = Drive(ramp, new(0, 100), 0, 0, 12.5f, false, 60, nose: false, gain: -0.139f); var r9 = Drive(ramp, new(0, 100), 0, 0, 12.5f, false, 60);
        check($"scrape: left ramp of 120 m at 45 km/h (before: {S(r0)}; now: {S(r9)})", r0.Front > 1f && r9.On && r9.Front < 0.5f && r9.Trailer < 0.9f);
        var quick = Line(new[] { new Vector3(0, 0, 200), new Vector3(0, 0, 0) }.Concat(Arc(0, 0, 0, 330, -60, 5)));
        var q0 = Drive(quick, new(0, 120), 0, 0, 28f, false, 60, nose: false, gain: -0.105f); var q9 = Drive(quick, new(0, 120), 0, 0, 28f, false, 60);
        check($"scrape: left bend of 330 m at 100 km/h (before: {S(q0)}; now: {S(q9)})", q9.On && q9.Front < 0.6f && q9.Front < q0.Front);

        // The wish and the lane change.
        Vector3[] trunk = { new(0, 0, 0), new(0, 0, -25), new(0, 0, -50) }, straight = Enumerable.Range(0, 36).Select(n => new Vector3(0, 0, -50 - 10 * n)).ToArray();
        var branch = Arc(0, -50, 0, 120, -90, 5);
        LanePath fork = LanePath.Turning(new[] { trunk, straight, branch }, new(0, 0, -1), new(0, 0, -1), 220f, -1, 200f, 40f, null)!.Value.Path;
        DesireView W(double t, int given, bool on, bool changing, Func<LanePath, bool>? too = null) => new(t, true, false, given, false, 29f, new(0, 0, -1), new(0, 0, -1), true, (_, _, _) => (fork, 0), on, changing, too);
        var w1 = new TurnDesire(); bool took = false; string said = "";
        for (double t = 1; t < 12; t += 0.1) { var o = w1.Step(W(t, t < 1.05 ? -1 : 0, t < 4.8, t < 4.8)); took |= o.Path != null; said += o.Note; }
        check($"scrape: a signal used for a lane change does not turn off as well ({said})", !took && w1.Now == TurnDesire.State.Off);
        var w2 = new TurnDesire(); took = false;
        for (double t = 1; t < 4; t += 0.1) took |= w2.Step(W(t, t < 1.05 ? -1 : 0, true, false, p => TurnDesire.Shared(p, null, p.Points))).Path != null;
        check($"scrape: the route takes that road too: left to lane assist ({w2.Status})", !took);
        var w3 = new TurnDesire(); took = false;
        for (double t = 1; t < 4; t += 0.1) took |= w3.Step(W(t, t < 1.05 ? -1 : 0, true, false, p => TurnDesire.Shared(p, new Vector3[] { new(0, 0, 0), new(0, 0, -100), new(0, 0, -400) }, new Vector3[] { new(0, 0, 0), new(0, 0, -400) }))).Path != null;
        check("scrape: the route goes straight on: your wish is taken", took);
        var hand = new LaneKeep(); KeepView H(double t, bool route) => new(t, true, true, route, 1, 10f, 0.4f, 0f, 0f, 100f, 0f, -0.16f, 0.05f);
        for (double t = 1; t < 3; t += 0.05) hand.Step(H(t, false));
        var weights = new List<float>(); for (double t = 3; t < 6; t += 0.05) { var o = hand.Step(H(t, true)); weights.Add(o.Steer == null ? 0 : o.Weight); }
        check($"smooth: hands the wheel back little by little ({string.Join(' ', weights.Where(x => x is > 0 and < 99).Select(x => x.ToString("F1")).Where((_, n) => n % 3 == 0))})", weights[^1] == 0 && weights.Count(x => x is > 0 and < 20) > 10);

        // Resuming.
        KeepView Still(double t, bool resume, float off = 0.5f) => new(t, true, true, false, 300, 0f, off, 0.1f, 0f, 100f, 0f, -0.16f, 0f, 0.01f, resume);
        var r1 = new LaneKeep(); r1.Step(Still(1, true));
        check("resume: standing, route gone for five minutes, GPS leads on: follows the green line again", r1.Now == LaneKeep.State.On);
        var r2 = new LaneKeep(); r2.Step(Still(1, false));
        check("resume: at the destination, or you just steered: does not", r2.Now == LaneKeep.State.Off);
        var r3 = new LaneKeep(); int starts = 0; bool on = false;
        for (double t = 1; t < 120; t += 0.1) { r3.Step(Still(t, true, (int)(t / 2) % 2 == 0 ? 0.5f : 9f)); bool n = r3.Now == LaneKeep.State.On; if (n && !on) starts++; on = n; }
        check($"resume: fails over and over: keeps trying, less often ({starts} times in 2 minutes)", starts is > 5 and < 14);
        var g = new WheelGain(); for (int i = 0; i < 1500; i++) { float st = 0.4f * MathF.Sin(i * 0.01f); g.Seen(i * 0.1, 5f, st, -0.21f * st); }
        check($"swing: learns another truck's steering ({new WheelGain().Value:F2} -> {g.Value:F2})", MathF.Abs(g.Value + 0.21f) < 0.015f);
        var w = new LaneWays(); var odd = new object(); for (int i = 0; i < 30; i++) w.Vote(1, i, new object(), true); w.Vote(1, 50, odd, false); w.Vote(1, 51, odd, false);
        check("ways: a road drawn the wrong way round goes by its own traffic", w.Way(1, odd) == -1 && w.Way(1, new object()) == 1);
    }
}
