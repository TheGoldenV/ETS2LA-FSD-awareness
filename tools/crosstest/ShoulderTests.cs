using System.Numerics;
using CrossTraffic;

/// <summary>The emergency lane: where it is, stopping on it, passing a queue on it, swerving onto it; and closed roads.</summary>
static class ShoulderTests
{
    static LanePath Line(params Vector3[] p) => LanePath.Follow([p], p[0], Vector3.Normalize(p[1] - p[0]), 900f)!;
    static Vector3[] Straight(float x, float from, float to) => Enumerable.Range(0, (int)(MathF.Abs(to - from) / 5) + 1).Select(i => new Vector3(x, 0, from + MathF.Sign(to - from) * 5 * i)).ToArray();

    class Car { public float Z, X, V, Len = 12f; public Func<double, Car, float>? Speed; }
    record Run1(float Closest, bool Hit, float EndSide, float EndSpeed, float Gone, float TrailerSide, string Notes, float MaxSide, float HitSpeed);

    // Truck and one 12 m trailer on a straight road northwards (z falls), lane 1 at x 0, emergency lane to the right.
    static Run1 Drive(double seconds, float speed, float side, List<Car> cars, float stripTo, Func<double, bool> lost, Func<double, bool> back, bool auto = true, bool swerve = true, bool jam = false, float cruise = 0, bool brakesOnly = false, bool quick = false, bool oncoming = false)
    {
        var strips = new List<Strip> { new(Straight(0, 50, -stripTo), 4f, 3.5f) };
        var whole = Straight(0, 50, -4000); var lanes = new List<Vector3[]> { whole };   // one list object: the lane search keeps an index of it
        var sd = new ShoulderDrive(); var ev = new Evade(); var lk = new LaneKeep(); var sw = new Swing();
        double yaw = 0, kappa = 0; Vector2 axle = new(side, 4.8f), tow = new(side, 4.2f + 8f); float v = speed, steer = 0, closest = 99, z0 = 0, maxSide = -9, hitSpeed = 0; string notes = ""; int tick = 0; float still = 0f; bool braking = false; SwingPlan? plan = null; bool hit = false, owned = false;
        for (double t = 0; t < seconds; t += 0.05)
        {
            var f = new Vector2((float)Math.Sin(yaw), -(float)Math.Cos(yaw)); var b = axle + f * 4.8f; var b3 = new Vector3(b.X, 0, b.Y); var f3 = new Vector3(f.X, 0, f.Y);
            foreach (var c in cars) 
            {
                if (c.Speed != null)
                {
                    c.V = c.Speed(t, c);
                    // They stop for a truck in front of them, as the game's do.
                    foreach (var p in new[] { b, axle, (axle + tow) / 2, tow })
                        if (MathF.Abs(p.X - c.X) < 2.6f && c.Z - c.Len / 2 - p.Y is > -2f and < 7f) c.V = 0;
                }
                c.Z -= c.V * 0.05f;
            }
            var own = LanePath.Follow(lanes, new Vector3(0, 0, b.Y), new Vector3(0, 0, -1), 260f)!;
            var road = Shoulder.Ahead(own, strips, 250f); var sight = LaneSight.Of(own, b3, f3, v);
            var near = cars.Select(c => new NearCar(b.Y - c.Z, c.X, c.V, c.Len)).Where(c => c.Along is > -100 and < 200).ToList();
            float brake = 0; bool steers = false;
            var e = brakesOnly ? default : ev.Step(new EvadeView(t, swerve, auto, false, v, -0.16f, steer, b.X, sight.Heading, 0f, 4.8f, 17f, road.Length, road.Across, road.Width, near));
            if (e.Note != null) notes += $"[{t:F1}] {e.Note} "; if (e.Active) { steer = e.Steer; brake = e.Brake; steers = true; }
            var o = sd.Step(new ShoulderView(t, auto && !ev.Active, false, v, b.X, sight.Heading, 17f, road.Length, road.Across, road.Width, near, lost(t), back(t), true, jam, 999f, e.Done, oncoming && !sd.Active && b.X < -2.2f));
            if (o.Note != null) notes += $"[{t:F1}] {o.Note} ";
            float throttle = 0;
            if (o.Pedal is > 0 and var h) brake = MathF.Max(brake, h); else if (o.Pedal is < 0 and var g) throttle = -g;
            if (!e.Active)
            {
                var path = o.Steers ? own.Shifted(sd.OffsetAt) : oncoming && b.X < -2.2f ? own.Shifted(_ => -4.5f) : own; var s2 = LaneSight.Of(path, b3, f3, v); sw.Passed(path, b3);
                if (v >= Swing.Fastest) plan = null;
                else if (tick++ % 2 == 0 || plan == null) plan = sw.Plan(path, new SwingView(b, f, v, -0.16f * steer, 4.8f, 0.6f, new[] { new Tow(tow, 8f) }, MathF.Min(0.15f, 2.5f / MathF.Max(v * v, 1f)), LaneKeep.RateAt(v) * 0.16f));
                if (o.Steers && !owned) lk.Rearm(); owned = o.Steers;
                steer = lk.Step(new KeepView(t, true, true, false, 1, v, s2.Offset, s2.Heading - 4.8f * s2.Bend, s2.Bend, s2.Left, (float)kappa, -0.16f, steer, plan?.Curvature, true, true)).Steer ?? steer;
                // Cruise control behind whatever is ahead in the lane.
                float want = cruise; foreach (var c in near) if (MathF.Abs(c.Side) < 1.7f && MathF.Abs(b.X) < 2f && c.Rear > 0) want = MathF.Min(want, MathF.Max(c.Speed, 0) + MathF.Sqrt(2 * 1.5f * MathF.Max(c.Rear - 3.5f, 0)));
                if (brake == 0 && throttle == 0 && cruise > 0) { if (v > want) brake = 0.08f; else if (v < want - 0.3f) throttle = 0.4f; }
            }
            // Full braking of 6 m/s² for the vehicle ahead, whenever it is in the way.
            var ahead = near.Where(c => MathF.Abs(c.Side - b.X) < 2.5f && c.Rear > -1f).OrderBy(c => c.Rear).FirstOrDefault();
            // The emergency brake (kept until the danger is over), a quarter of a second after the vehicle shows up; the same with and without the swerve.
            float cl = v - ahead.Speed;
            if (quick && !e.Active && t > 0.25 && ahead.Length > 0 && cl > 0 && (braking |= ahead.Rear < cl * 0.4f + cl * cl / 19f)) brake = 1;
            v = MathF.Max(0, v - (brake < 0.2f ? brake * 30f : MathF.Min(6f + (brake - 0.2f) * 11f, 11.5f)) * 0.05f + throttle * 2f * 0.05f);
            for (int n = 0; n < 5; n++) { kappa += (-0.16 * steer - kappa) * 0.01 / 0.25; yaw += kappa * v * 0.01; axle += new Vector2((float)Math.Sin(yaw), -(float)Math.Cos(yaw)) * v * 0.01f; var hh = axle + new Vector2((float)Math.Sin(yaw), -(float)Math.Cos(yaw)) * 0.6f; tow = hh + Vector2.Normalize(tow - hh) * 8f; }
            z0 += v * 0.05f; maxSide = MathF.Max(maxSide, b.X);
            foreach (var c in cars)
                for (float s = 0; s <= 1; s += 0.1f)
                {
                    // Points along both sides of truck and trailer against the car's box.
                    foreach (var (at, dir, len) in new[] { (axle + f * 4.8f, -f, 6.5f), (axle + f * 0.6f, Vector2.Normalize(tow - axle - f * 0.6f), 12f) })
                        foreach (float w in new[] { -1.28f, 0f, 1.28f })
                        {
                            var p = at + dir * len * s + new Vector2(-dir.Y, dir.X) * w; float dx = MathF.Abs(p.X - c.X) - 1.25f, dz = MathF.Abs(p.Y - c.Z) - c.Len / 2;
                            if (dx < 0 && dz < 0 && !hit) { hit = true; hitSpeed = v - c.V; } if (dz < 0) closest = MathF.Min(closest, dx);
                        }
                }
            if (hit || (quick && cars.All(c => c.Z > b.Y + 14f || v <= c.V))) break;
            if (!auto && notes.Contains("yours again")) break;
            still = v < 0.01f ? still + 0.05f : 0f; if (still > 25f && cars.All(c => c.Speed == null)) break;
        }
        var fe = axle + new Vector2((float)Math.Sin(yaw), 0) * 4.8f;
        return new(closest, hit, fe.X, v, z0, tow.X, notes, maxSide, hitSpeed);
    }

    public static void Run(Action<string, bool> check)
    {
        var spent = new System.Collections.Concurrent.ConcurrentBag<(double S, string What)>();
        // Two lanes each way, middle at x 0, nodes running south to north: ETS2LA's "right" lies on the left.
        Vector3[] L(float x) => Straight(x, 0, -100);
        var rh = Shoulder.Outer([L(3), L(7.5f)], new(0, 0, -50), true, false); var lh = Shoulder.Outer([L(-3), L(-7.5f)], new(0, 0, -50), true, true); var ow = Shoulder.Outer([L(4.5f), L(0), L(-4.5f)], new(0, 0, -50), false, true);
        check("shoulder: outermost lane, not the one at the median, on both halves and on one-way roads", rh.Lane[0].X == 7.5f && rh.Right && lh.Lane[0].X == -7.5f && !lh.Right && lh.Driven[0].Z == -100 && ow.Lane[0].X == 4.5f && ow.Right);
        check("shoulder: never the one of the other direction", Shoulder.Ahead(Line(L(7.5f)), [new(L(7.5f).Reverse().ToArray(), 4f, 3.5f)], 90f).Length == 0f);
        bool No(double t) => false;
        // Three at a time and out of the way: the game may be running.
        var turns = new System.Threading.SemaphoreSlim(3);
        Task<Run1> Go(Func<Run1> f, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(f))] string what = "") => Task.Factory.StartNew(() => { System.Threading.Thread.CurrentThread.Priority = System.Threading.ThreadPriority.BelowNormal; turns.Wait(); var w = System.Diagnostics.Stopwatch.StartNew(); try { return f(); } finally { spent.Add((w.Elapsed.TotalSeconds, what)); turns.Release(); } }, TaskCreationOptions.LongRunning);
        List<Car> Jam(float first, int n, Func<double, Car, float>? how = null) => Enumerable.Range(0, n).SelectMany(i => new[] { new Car { Z = -(first + 16 * i), X = 0, Speed = how }, new Car { Z = -(first + 5 + 16 * i), X = -4.5f, Speed = how } }).ToList();
        var cars4 = Jam(230, 12); cars4.Add(new Car { Z = -300, X = 4f, V = 0 });
        var w1T = Go(() => Drive(20, 11f, -4.5f, new() { new Car { Z = -130, X = -4.5f, V = -16.7f, Len = 5 } }, 0, No, No, cruise: 11f, oncoming: true));
        var w2T = Go(() => Drive(20, 11f, -4.5f, new(), 0, No, No, cruise: 11f, oncoming: true));
        var w3T = Go(() => Drive(40, 25f, -4.5f, new() { new Car { Z = -30, X = 0f, V = 17f, Len = 14 } }, 0, No, No, cruise: 25f, oncoming: true));
        var w4T = Go(() => Drive(20, 0f, -4.5f, new() { new Car { Z = -10, X = -4.5f, V = 0f, Len = 6 } }, 0, No, No, oncoming: true));
        var w5T = Go(() => Drive(40, 0f, -4.5f, new() { new Car { Z = -23, X = -4.5f, V = 0f, Len = 6 } }, 0, No, No, cruise: 4f, oncoming: true));
        var l1T = Go(() => Drive(40, 25f, 0f, new() { new Car { Z = -150, X = 0, V = 26 }, new Car { Z = 60, X = -4.5f, V = 28 } }, 3000, t => t > 2, No));
        var l2T = Go(() => Drive(40, 25f, -4.5f, new() { new Car { Z = -170, X = 0, V = 27 } }, 3000, t => t > 2, No));
        var l3T = Go(() => Drive(20, 25f, 0f, new() { new Car { Z = -140, X = 4f, V = 0 } }, 3000, t => t > 2, No, swerve: false));
        var l4T = Go(() => Drive(75, 22f, 0f, Enumerable.Range(0, 9).Select(i => new Car { Z = 90 + i * 45 + (i > 4 ? 160 : 0), X = 0, V = 0, Speed = (t, c) => t < 20 ? 0 : 20 }).ToList(), 3000, t => t is > 2 and < 30, t => t > 30, cruise: 20f));
        var j1T = Go(() => Drive(110, 22f, 0f, Jam(230, 12), 3000, No, No, jam: true, cruise: 22f));
        var j2T = Go(() => Drive(60, 22f, 0f, Jam(230, 12), 3000, No, No, jam: false, cruise: 22f));
        var j3T = Go(() => Drive(150, 22f, 0f, Jam(230, 30, (t, c) => t < 60 ? 0f : (t % 20 < 12 ? 2.5f : 0f)), 420, No, No, jam: true, cruise: 22f));
        var j4T = Go(() => Drive(60, 22f, 0f, cars4, 3000, No, No, jam: true, cruise: 22f));
        var j5T = Go(() => Drive(60, 22f, 0f, new() { new Car { Z = -230, X = 0, V = 0 } }, 3000, No, No, jam: true, cruise: 22f));
        var mT = Go(() => Drive(20, 40f, 0f, new() { new Car { Z = -88, X = 0, V = 0 } }, 3000, No, No, auto: false));
        var fullT = Go(() => Drive(45, 40f, 0f, new() { new Car { Z = -88, X = 0, V = 0 } }, 3000, No, No, cruise: 22f));
        var s1T = Go(() => Drive(10, 40f, 0f, new() { new Car { Z = -88, X = 0, V = 0 }, new Car { Z = -100, X = 4f, V = 0 } }, 3000, No, No));
        var chT = Go(() => Drive(14, 40f, -2f, new() { new Car { Z = -82, X = 0, V = 3 } }, 3000, No, No));
        check("shoulder: 3.5 m, railing at its edge or beyond: all of it; half a metre in: 3.0; blocked: none", Shoulder.Usable(3.5f, false, [0f, 13f]) == 3.5f && Shoulder.Usable(3.5f, false, [-0.5f]) == 3f && Shoulder.Usable(3.5f, true, []) == 0f);
        var a = Straight(0, 0, -120); var b = Straight(0, -120, -300); var lane = Line(Straight(0, 0, -600));
        var two = Shoulder.Ahead(lane, [new(a, 4f, 3.5f), new(b, 4f, 3.5f)], 250f); var one = Shoulder.Ahead(lane, [new(a, 4f, 3.5f)], 250f); var other = Shoulder.Ahead(lane, [new(Straight(-4.5f, 0, -300), 4f, 3.5f)], 250f);
        check($"shoulder: goes on over road pieces ({two.Length:F0} m), ends with the last ({one.Length:F0} m), none from the inner lane", two.Length > 230 && one.Length is > 110 and < 125 && other.Length == 0);

        // Pulling over.
        var (w1, w2, w3, w4, w5) = (w1T.Result, w2T.Result, w3T.Result, w4T.Result, w5T.Result);
        var l1 = l1T.Result;
        check($"shoulder: route lost at 90 km/h: stops on it ({l1.EndSide:F1} m over, trailer {l1.TrailerSide:F1}, after {l1.Gone:F0} m; {l1.Notes})", !l1.Hit && l1.EndSpeed < 0.3f && MathF.Abs(l1.EndSide - 4f) < 0.4f && MathF.Abs(l1.TrailerSide - 4f) < 0.5f && l1.MaxSide < 4.8f);
        var l2 = l2T.Result;
        check($"shoulder: from the second lane as well, across the outer one ({l2.EndSide:F1} m over; {l2.Notes})", !l2.Hit && l2.EndSpeed < 0.3f && MathF.Abs(l2.EndSide - 4f) < 0.4f);
        var l3 = l3T.Result;
        check($"shoulder: a car standing on it: only pulls over once past it ({l3.Notes})", !l3.Hit && !l3.Notes.StartsWith("[3") && !l3.Notes.StartsWith("[4"));
        var l4 = l4T.Result;
        check($"shoulder: route back: waits for a gap, goes back in and drives on ({l4.EndSide:F1} m, {l4.EndSpeed * 3.6f:F0} km/h; {l4.Notes})", !l4.Hit && MathF.Abs(l4.EndSide) < 0.5f && l4.EndSpeed > 10 && l4.Notes.Contains("back in the lane"));

        // A standing queue 150 m long, both lanes, then a free road.
        var j1 = j1T.Result;
        check($"jam: standing queue: stops short, passes it on the emergency lane, goes back in ({j1.EndSide:F1} m, {j1.Gone:F0} m driven, closest {j1.Closest:F1} m; {j1.Notes})", !j1.Hit && j1.Gone > 600 && MathF.Abs(j1.EndSide) < 0.5f && j1.Closest > 0.35f);
        var j2 = j2T.Result;
        check("jam: switched off: waits in the queue", !j2.Hit && j2.MaxSide < 0.4f && j2.Gone < 260);
        var j3 = j3T.Result;
        check($"jam: the emergency lane ends beside the queue: stops before it or goes back in, hits nobody ({j3.EndSide:F1} m, {j3.Gone:F0} m; {j3.Notes})", !j3.Hit && (j3.Gone < 425 || j3.EndSide < 1f));
        var j4 = j4T.Result;
        check("jam: someone broken down on it: stays in the queue", !j4.Hit && j4.MaxSide < 0.4f);
        var j5 = j5T.Result;
        check("jam: one car waiting is no jam", !j5.Hit && j5.MaxSide < 0.4f);

        // Swerving: over a table of closing speeds and gaps, against braking only.
        int saved = 0, worse = 0, tried = 0, both = 0; var table = new List<string>(); var cells = new List<(float Closing, float Gap, Task<Run1> P, Task<Run1> E)>();
        foreach (float closing in new[] { 20f, 26f, 33f, 40f, 47f })
        {
            for (float gap = MathF.Round(closing * 1.2f); gap <= closing * 2.9f; gap += MathF.Round(closing * 0.17f))
            {
                float own = MathF.Max(25f, closing), g = gap, cl = closing; Func<List<Car>> cars = () => new() { new() { Z = -(g + 6), X = 0, V = own - cl } };
                cells.Add((closing, gap, Go(() => Drive(7, own, 0f, cars(), 3000, No, No, brakesOnly: true, quick: true)), Go(() => Drive(7, own, 0f, cars(), 3000, No, No, quick: true))));
            }
        }
        foreach (var g in cells.GroupBy(x => x.Closing))
        {
            string row = $"{g.Key * 3.6f:F0} km/h:";
            foreach (var (_, gap, pT, eT) in g)
            {
                var (plain, ev) = (pT.Result, eT.Result);
                if (!ev.Notes.Contains("Swerve")) { if (plain.Hit) row += $" -{gap:F0}"; continue; }
                tried++; if (plain.Hit && !ev.Hit) { saved++; row += $" {gap:F0}"; } else if (ev.Hit && plain.Hit) { both++; row += $" [{gap:F0}: {plain.HitSpeed * 3.6f:F0} braking, {ev.HitSpeed * 3.6f:F0} swerving]"; } else if (ev.Hit) { worse++; row += $" {gap:F0}!(plain {plain.HitSpeed * 3.6f:F0}, swerve {ev.HitSpeed * 3.6f:F0} km/h)"; } else row += $" ({gap:F0})";
            }
            table.Add(row);
        }
        check($"swerve: gets clear where braking alone hits, at these gaps in metres: {string.Join(" | ", table)}; {saved} saved of {tried}, {both} hit either way, {worse} hit only by swerving", saved >= 2 && worse == 0);
        var m = mT.Result;
        check($"swerve: assists off as well, then stops there ({m.EndSide:F1} m over, {m.EndSpeed * 3.6f:F0} km/h; {m.Notes})", !m.Hit && MathF.Abs(m.EndSide - 4f) < 0.7f && m.EndSpeed < 1.2f && m.MaxSide < 5f);
        var full = fullT.Result;
        check($"swerve: past the vehicle it goes back in by itself ({full.EndSide:F1} m; {full.Notes})", !full.Hit && MathF.Abs(full.EndSide) < 0.5f && full.Notes.Contains("back in the lane"));
        var s1 = s1T.Result;
        check("swerve: emergency lane taken: does not", s1.Notes == "" && s1.MaxSide < 0.4f);
        var ch = chT.Result;
        check($"swerve: half way through a change to the right, a slow vehicle there ({(ch.Hit ? "hit" : "clear")}; {ch.Notes})", !ch.Hit || ch.Notes == "");

        Console.WriteLine($"     time: {spent.Sum(x => x.S):F0} s in all; slowest {string.Join(" | ", spent.OrderByDescending(x => x.S).Take(5).Select(x => $"{x.S:F0} s {x.What[..Math.Min(60, x.What.Length)]}"))}");
        // The oncoming lane (x -4.5), your own at 0.
        check($"wrong lane: 40 km/h, someone coming at 60 from 130 m: back on your side in time ({w1.EndSide:F1} m, closest {w1.Closest:F1} m; {w1.Notes})", !w1.Hit && MathF.Abs(w1.EndSide) < 0.5f && w1.Notes.Contains("back in your lane"));
        check($"wrong lane: nobody about: goes back as well ({w2.EndSide:F1} m; {w2.Notes})", !w2.Hit && MathF.Abs(w2.EndSide) < 0.5f);
        check($"wrong lane: overtaking with nobody coming: only once past ({w3.EndSide:F1} m, {w3.Gone:F0} m; {w3.Notes})", !w3.Hit && MathF.Abs(w3.EndSide) < 0.5f && w3.Closest > 0.8f && !w3.Notes.StartsWith("[1.") && !w3.Notes.StartsWith("[2."));
        check($"wrong lane: standing nose to nose: left to the wrong-side recovery, which backs up first ({w4.EndSide:F1} m; {w4.Notes})", !w4.Hit && w4.Notes == "");
        check($"wrong lane: standing, 20 m free: pulls round onto your side ({w5.EndSide:F1} m, trailer {w5.TrailerSide:F1}, closest {w5.Closest:F1} m; {w5.Notes})", !w5.Hit && MathF.Abs(w5.EndSide) < 0.6f);
        // Lane directions: the map's word stands against two overtaking cars, not against four.
        var ways = new LaneWays(); var lw = L(3); check("ways: known from the map at once", ways.Way(LaneWays.RightHalf, lw, LaneWays.Driven(false, false)) == -1 && LaneWays.Driven(true, false) == 1 && LaneWays.Driven(true, true) == 0);
        ways.Vote(1, 1, lw, true); ways.Vote(1, 2, lw, true); bool two2 = ways.Way(1, lw, -1) == -1; ways.Vote(1, 3, lw, true); ways.Vote(1, 4, lw, true); check("ways: two cars the other way are overtaking, four are right", two2 && ways.Way(1, lw, -1) == 1);
        // Standing on the wrong side with lane keep on no longer counts as busy: that is in the plugin. The recovery itself:
        var ws = new WrongSide(); string wn = ""; for (double t = 0; t < 9; t += 0.05) { var r = ws.Step(new WrongView(t, true, true, false, false, 0f, 1, -0.16f, -4.5f, 0f, false, 17f, 0f, 0f, [new Near(10f, 0.5f, 0f, 6.2f, true)])); if (r.Note != null) wn += $"[{t:F1}] {r.Note} "; }
        check($"wrong lane: the recovery starts 6 s after stopping, 7 m from the car ({wn})", wn.StartsWith("[6.0") && wn.Contains("backing up"));

        // Turn desire: the signal is the wish.
        Vector3[] street = Straight(0, 0, -70), onward = Straight(0, -80, -400), across0 = Straight(0, -70, -80);
        var corner = Enumerable.Range(0, 11).Select(i => { double a = Math.PI / 2 * i / 10; return new Vector3((float)(10 - 10 * Math.Cos(a)), 0, (float)(-70 - 10 * Math.Sin(a))); }).ToArray(); var side1 = new[] { new Vector3(10, 0, -80), new Vector3(60, 0, -80), new Vector3(110, 0, -80) };
        var town = new List<Vector3[]> { street, onward, across0, corner, side1 };
        (string Notes, TurnDesire D) Wish(Func<double, bool> on, Func<double, bool> changing, List<Vector3[]> map, double until, float v = 5f, Func<double, bool>? cancel = null)
        {
            var d = new TurnDesire(); string n = ""; float z = 0;
            for (double t = 1; t < until; t += 0.05) { var at = new Vector3(0, 0, -z); var o = d.Step(new DesireView(t, true, false, t < 1.04 ? 1 : 0, cancel?.Invoke(t) ?? false, v, at, new(0, 0, -1), true, (s, within, over) => LanePath.Turning(map, at, new(0, 0, -1), 220f, s, within, over), on(t), changing(t))); if (o.Note != null) n += $"[{t:F1}] {o.Note} "; z += v * 0.05f; }
            return (n, d);
        }
        var k1 = Wish(t => t < 5, _ => false, town, 7); check($"desire: under way, signal out, whoever did it: dropped within half a second ({k1.Notes})", k1.Notes.Contains("taking the road") && k1.Notes.Contains("[5.4] Turn desire: the right signal is out, dropped") && k1.D.Now == TurnDesire.State.Off);
        var k2 = Wish(t => t < 1.8 || t > 2.05, _ => false, town, 7); check($"desire: a flicker of the signal is not a switch-off ({k2.Notes})", k2.D.Now == TurnDesire.State.Going);
        var k3 = Wish(t => t < 4.5, t => t < 3, town, 7); check($"desire: signal for getting back in or a lane change, out 1.5 s after it: no road taken ({k3.Notes})", !k3.Notes.Contains("taking") && k3.D.Now == TurnDesire.State.Off);
        var k4 = Wish(_ => true, t => t < 3, town, 7); check($"desire: signal left on after the change: then it is for the road ({k4.Notes})", k4.Notes.Contains("[5.5] Turn desire: taking"));
        var k5 = Wish(t => t < 14.6, _ => false, town, 15.4); check($"desire: signal out in the corner itself: driven to the end ({k5.Notes})", !k5.Notes.Contains("is out"));
        // The blocked street of 22 Dec 00:53: the junction's way into it goes too.
        var shut1 = ClosedRoads.Closed([side1], new(0, 0, 0), null); var into = ClosedRoads.Into(town, shut1, l => l == corner || l == across0);
        var left1 = town.Except(shut1).Except(into).ToList(); var k6 = Wish(_ => true, _ => false, left1, 9);
        check($"desire: blocked side street: not offered, straight on stays ({k6.Notes})", into.Count == 1 && into[0] == corner && !k6.Notes.Contains("taking") && LanePath.Follow(left1, new(0, 0, -2), new(0, 0, -1), 200f) is { } st && LaneSight.Length(st) > 150f);

        // The closed road of 22 Dec 00:16:31.
        var shut = Straight(0, -20, -120); var open = new[] { new Vector3(0, 0, -15), new Vector3(20, 0, -20), new Vector3(100, 0, -20) };
        var route = Enumerable.Range(0, 30).Select(i => (new Vector3(0, 0, -5f * i), 5f * i)).ToList();
        var near2 = ClosedRoads.Closed([shut], new(0, 0, 0), open);
        check($"closed road: the route runs into it in {ClosedRoads.Ahead(route, near2, 60f):F0} m", near2.Count == 1 && ClosedRoads.Ahead(route, near2, 60f) is > 15f and < 30f && ClosedRoads.Hidden(false, false) && !ClosedRoads.Hidden(true, false));
        check("closed road: a hidden piece of motorway is not one, a hidden town street is",
              !ClosedRoads.Hidden(false, false, "template46") && ClosedRoads.Hidden(false, false, "ger4") && !ClosedRoads.Hidden(true, false, "ger4"));
        check("closed road: the GPS goes there, or you are on it: open", ClosedRoads.Closed([shut], new(0, 0, 0), Straight(0, 0, -300)).Count == 0 && ClosedRoads.Closed([shut], new(0, 0, -50), open).Count == 0);
        var tr = new RouteTrust();
        check("closed road: green line first while it lasts, only with a green line to follow", tr.Bad(1, 0f, null, 0f, false, true, 25f) && !new RouteTrust().Bad(1, 0f, null, 0f, false, false, 25f));
    }
}
