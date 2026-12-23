using System.Numerics;
using Autonomy;

/// <summary>
///  Backing up and going round, driven to the end in a small pretend game: gears that take a moment, a wheel that lags, a trailer
///  that folds if it is pushed wrongly, and walls that stop the truck. Whether it touches anything is judged here, not by the plan.
/// </summary>
public static class BackOutTests
{
    private static readonly RigModel Solo = new(RigUnit.Truck(4.9f, 1.1f, 1.275f)), Semi = new(RigUnit.Truck(4.9f, 1.1f, 1.275f), RigUnit.Trailer(7.7f, 1.6f, 12.1f, 1.275f));

    public sealed record Course(string Name, RigModel Rig, Vector3[] Route, ObstacleField Hard, ObstacleField Rails, IReadOnlyList<RealWay> Ways)
    {
        public Func<double, string>? Waits; public Func<double, float>? Behind; public Func<double, bool>? You; public Func<double, bool>? Coming;
        public float Aside = 0f; public (Vector2 Nose, float Turned, float Folded)? Crashed; public bool Reverses = true, Scanned = true; public double Time = 240;
    }

    public sealed record Ran(bool Past, bool Moved, float Back, float Air, float Off, float Angle, double Took, List<string> Notes, List<(Vector2 Nose, Vector2 Tail)> Way, string Hit);

    private static readonly List<double> searches = new();

    public static Ran Drive(Course c)
    {
        var rig = c.Rig;
        var line = c.Route;
        float pull = rig.Units[0].Pull, bend = 0f, speed = 0f, wheel = 0f, back = 0f, air = 3f, y = line[0].Y;
        int gear = 1;
        double gearAt = -1;
        int gearTo = 1;
        var notes = new List<string>();
        var track = new List<(Vector2, Vector2)>();
        string hit = "";
        // It came along the route, up to where it stands against something.
        Vector2 first = new(line[0].X, line[0].Z), way = Vector2.Normalize(new Vector2(line[1].X, line[1].Z) - first);
        var at = rig.Straight(first + new Vector2(-way.Y, way.X) * c.Aside, way);
        var o = new BackOut((job, least) =>
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            var found = BackFinder.Find(job, least);
            lock (searches) searches.Add(clock.Elapsed.TotalSeconds);
            return Task.FromResult(found);
        });
        bool Touch(RigPose[] p, float margin) => Enumerable.Range(0, p.Length).Any(u => c.Hard.Hits(rig.BoxOf(u, p[u]), y, margin, 3.7f) || c.Rails.Hits(rig.BoxOf(u, p[u]), y, margin - 0.1f, 3.7f));
        float Look(RigPose[] p) { float a = 3f; for (int u = 0; u < p.Length; u++) { var (l, r) = c.Hard.Room(rig.BoxOf(u, p[u]), y, 3f, 3.7f); a = MathF.Min(a, MathF.Min(l, r)); } return a; }
        double now = 1000;
        BackView View(double stood) => new(now, true, false, "", speed, gear, rig, at, y, stood, 999, false, 99f, false, -0.155f, wheel, () => null);
        Vector2 Nose() => at[0].At(pull);
        int Near() { int b = 0; for (int i = 1; i < line.Length; i++) if (Vector2.DistanceSquared(new(line[i].X, line[i].Z), Nose()) < Vector2.DistanceSquared(new(line[b].X, line[b].Z), Nose())) b = i; return b; }
        if (c.Crashed is { } crash)
        {
            // Turned to the right of the road by so many degrees, the trailer still behind by some of that.
            Vector2 Turned(float deg) { var (sn, cs) = MathF.SinCos(deg / 57.3f); return new(way.X * cs - way.Y * sn, way.X * sn + way.Y * cs); }
            Vector2 f = Turned(crash.Turned), g = Turned(crash.Turned - crash.Folded);
            at[0] = new RigPose(crash.Nose - f * pull, f);
            if (at.Length > 1) at[1] = new RigPose(at[0].At(rig.Units[0].Hitch) - g * rig.Units[1].Pull, g);
            o.Step(View(0));
        }
        else for (float s = 0f; s < 400f; s += 0.1f)
        {
            int n = Near();
            y = line[n].Y;
            Vector2 aim = new Vector2(line[Math.Min(n + 4, line.Length - 1)].X, line[Math.Min(n + 4, line.Length - 1)].Z) + new Vector2(-at[0].Forward.Y, at[0].Forward.X) * c.Aside, d = aim - at[0].Axle;
            float want = 2f * MathF.Sin(BackDrive.Angle(at[0].Forward, Vector2.Normalize(d))) / d.Length();
            bend += Math.Clamp(want - bend, -0.01f, 0.01f);
            var next = at.ToArray();
            BackDrive.Move(rig, next, 0.1f, bend);
            if (Touch(next, 0f) || n > line.Length - 6) break;
            at = next;
            o.Step(View(0));
        }
        Vector2 start = at[0].Axle, startWay = at[0].Forward;
        wheel = bend / -0.155f;
        now += 1;

        double t0 = now, done = -1;
        bool touching = Touch(at, 0.05f), moved = false;
        var lag = new Queue<float>(Enumerable.Repeat(wheel, 6));
        int touches = 0;
        double hitAt = -100;
        for (; now - t0 < c.Time; now += 0.05)
        {
            string waits = c.Waits?.Invoke(now - t0) ?? "";
            float behind = c.Behind?.Invoke(now - t0) ?? 99f;
            BackJob? Job() => new(rig, o.Came(at, y), FitDrive.FromHere(line, Nose(), at[0].Forward, 20f).Take(150).ToArray(), c.Hard, c.Rails, c.Ways, Array.Empty<Box>(), 3.7f, behind, FitJudge.Aside);
            bool stands = MathF.Abs(speed) < 0.1f;
            bool after = c.Crashed != null && now - t0 < 30;
            var v = new BackView(now, c.Scanned, c.You?.Invoke(now - t0) ?? false, waits, speed, gear, rig, at, y, stands && !o.Busy && c.Crashed == null ? now - t0 : 0, after ? now - t0 + 5 : now - hitAt, after && stands && !o.Busy, behind, c.Coming?.Invoke(now - t0) ?? false, -0.155f, wheel, () => Job());
            var r = o.Step(v);
            if (r.Panel == null) hit = "no panel text";
            if (r.Note != null) notes.Add($"{now - t0:F1} {r.Note}");
            if (r.Order is { } q)
            {
                if (q.Reverse) (gearTo, gearAt) = (-1, now + 0.6);
                if (q.Drive) (gearTo, gearAt) = (1, now + 0.6);
            }
            if (gearAt > 0 && now >= gearAt && MathF.Abs(speed) < 0.6f) { gear = c.Reverses || gearTo > 0 ? gearTo : gear; gearAt = -1; }
            lag.Enqueue(r.Steer ?? (o.Busy ? wheel : 0f));
            wheel += Math.Clamp(lag.Dequeue() - wheel, -0.06f, 0.06f);
            float pedal = r.Order is { } w ? w.Brake - w.Throttle : r.Hold is { } h ? Wish.Pedal(speed, h == 0f ? 0f : null, h > 0f ? h : null) : 0.2f;
            float force = pedal < 0f ? -pedal * 2.2f * gear : 0f, slow = (pedal > 0f ? pedal * 6f : 0f) + 0.12f;
            speed += force * 0.05f;
            speed = MathF.Abs(speed) <= slow * 0.05f ? 0f : speed - MathF.Sign(speed) * slow * 0.05f;
            if (speed != 0f)
            {
                var next = at.ToArray();
                BackDrive.Move(rig, next, speed * 0.05f, wheel * -0.155f);
                if (Touch(next, 0f) && !(touching && Touch(at, 0f)))
                {
                    if (hit == "") hit = $"{Nose().X:F1}, {Nose().Y:F1} after {now - t0:F0} s, {o.Now}";
                    if (++touches > 3) hitAt = now;
                    speed = 0f;
                }
                else at = next;
                y = line[Near()].Y;
                moved |= Vector2.Distance(at[0].Axle, start) > 0.3f;
                back = MathF.Max(back, -Vector2.Dot(at[0].Axle - start, startWay));
                if (touching && !Touch(at, 0.1f)) touching = false;
                if (!touching) air = MathF.Min(air, Look(at));
                if (track.Count == 0 || Vector2.Distance(track[^1].Item1, Nose()) > 0.5f) track.Add((Nose(), at[^1].At(rig.Units[^1].Rear)));
            }
            if (notes.Count > 0 && notes[^1].Contains("past it")) { done = now; break; }
            if (!o.Busy && notes.Count > 0 && notes[^1].Contains("over to you") && now - t0 > 20) break;
        }
        int e = Near();
        Vector2 on = new(line[e].X, line[e].Z), dir = Vector2.Normalize(new Vector2(line[Math.Min(e + 1, line.Length - 1)].X, line[Math.Min(e + 1, line.Length - 1)].Z) - new Vector2(line[Math.Max(e - 1, 0)].X, line[Math.Max(e - 1, 0)].Z));
        return new Ran(done > 0, moved, back, air, Vector2.Dot(Nose() - on, new(-dir.Y, dir.X)), BackDrive.Angle(dir, at[0].Forward) * 57.3f, (done > 0 ? done : now) - t0, notes, track, hit);
    }

    private sealed class Place
    {
        private readonly List<Column> all = new();
        public Place Wall(float x0, float a0, float x1, float a1)
        {
            Vector2 p = new(x0, -a0), q = new(x1, -a1);
            int n = Math.Max(1, (int)(Vector2.Distance(p, q) / 0.08f));
            for (int i = 0; i <= n; i++) { var r = Vector2.Lerp(p, q, (float)i / n); all.Add(new Column(r.X, r.Y, 0f, 3f)); }
            return this;
        }
        public Place Island(float x0, float x1, float a0, float a1) => Wall(x0, a0, x1, a0).Wall(x1, a0, x1, a1).Wall(x1, a1, x0, a1).Wall(x0, a1, x0, a0);
        public ObstacleField Field => new(all);
    }

    private static Vector3[] Straight(float length) => Enumerable.Range(0, (int)(length / 2f)).Select(i => new Vector3(0, 0, -i * 2f)).ToArray();

    public static void Run(Action<string, bool> check)
    {
        void Say(string name, Ran r, bool ok, string what) => check($"{name}: {what} (back {r.Back:F1} m, {r.Air:F2} m of air, ends {r.Off:F1} m and {r.Angle:F0}° off, {r.Took:F0} s{(r.Hit == "" ? "" : ", TOUCHED at " + r.Hit)}){(ok ? "" : " | " + string.Join(" | ", r.Notes))}", ok);

        foreach (var (name, rig) in new[] { ("truck", Solo), ("truck and trailer", Semi) })
        {
            // A block half across the lane: back, and past it on the right.
            var course = new Course(name, rig, Straight(240f), new Place().Island(-3f, 0.2f, 90f, 100f).Field, ObstacleField.Empty, Array.Empty<RealWay>());
            var r = Drive(course);
            Say($"{name}, block half across the lane", r, r.Past && r.Hit == "" && r.Back is > 2f and < 32f && MathF.Abs(r.Off) < 0.8f, "backs up and goes past it");
            r = Drive(course with { Waits = t => "a traffic light" });
            Say($"{name}, waiting at a light", r, !r.Moved && r.Notes.Count == 0, "stays where it is");
            r = Drive(course with { You = t => t > 12 && t < 13 });
            Say($"{name}, you take over on the way", r, !r.Past && r.Notes.Any(n => n.Contains("over to you")), "lets go");
            r = Drive(course with { Behind = t => 4f });
            Say($"{name}, a car close behind", r, r.Back < 0.5f, "does not go back");
            r = Drive(course with { Reverses = false });
            Say($"{name}, reverse does not go in", r, !r.Moved && r.Notes.Any(n => n.Contains("did not go in")), "says so");
            r = Drive(course with { Coming = t => t > 7 });
            Say($"{name}, somebody comes up behind", r, r.Back < 6f && r.Hit == "", "stops going back");

            // Closed from side to side.
            r = Drive(course with { Hard = new Place().Wall(-14f, 90f, 14f, 90f).Field });
            Say($"{name}, closed from side to side", r, !r.Moved && r.Notes.Any(n => n.Contains("found no way")), "stays and says so");
            // The way past is narrower than the truck.
            r = Drive(course with { Hard = new Place().Island(-3f, 0.2f, 90f, 100f).Island(2.6f, 8f, 80f, 110f).Wall(-3f, 90f, -9f, 90f).Field });
            Say($"{name}, gap of 2.4 m", r, !r.Moved && r.Notes.Any(n => n.Contains("found no way")), "does not try it");
        }
        {
            var r = Drive(new Course("double", new RigModel(Semi.Units[0], Semi.Units[1], RigUnit.Trailer(5f, 1f, 8f, 1.275f)), Straight(240f), new Place().Island(-3f, 0.2f, 90f, 100f).Field, ObstacleField.Empty, Array.Empty<RealWay>()));
            Say("two trailers", r, !r.Moved && r.Notes.Any(n => n.Contains("two trailers")), "leaves it to you");
        }

        // After a spin: the nose in the railing beside the road, turned away from it, and no way it came to roll back along.
        int back2 = 0, tried = 0;
        var wrong = new List<string>();
        foreach (var rig in new[] { Solo, Semi })
            foreach (float turned in new[] { -60f, -40f, -25f, -12f, 12f, 25f, 40f, 60f })
                foreach (float fold in rig.Count > 1 ? new[] { 0f, 15f, -15f } : new[] { 0f })
                {
                    var walls = new Place().Wall(5.5f, 0f, 5.5f, 238f).Wall(-9f, 0f, -9f, 238f).Field;
                    float side = turned > 0f ? 5.5f : -9f;
                    // Its corner touches, its nose is a little further in.
                    var nose = new Vector2(side - MathF.Sign(turned) * (1.275f * MathF.Cos(turned / 57.3f) + 0.12f), -100f);
                    var r = Drive(new Course("spun", rig, Straight(400f), ObstacleField.Empty, walls, Array.Empty<RealWay>()) { Crashed = (nose, turned, fold) });
                    tried++;
                    if (r.Past) back2++;
                    if (r.Hit != "" || (r.Past && (MathF.Abs(r.Off) > 1f || MathF.Abs(r.Angle) > 12f))) wrong.Add($"{turned} deg, trailer {fold}, {rig.Count} parts: hit '{r.Hit}', ends {r.Off:F1} m, {r.Angle:F0} deg off; {string.Join(" | ", r.Notes)}");
                    if (Environment.GetEnvironmentVariable("BACKOUT_TELL") != null) Console.WriteLine($"  spun {turned} fold {fold} parts {rig.Count}: past {r.Past} back {r.Back:F1} off {r.Off:F1} ang {r.Angle:F0} hit {r.Hit} | {string.Join(" | ", r.Notes)}");
                }
        check($"nose in the railing after a spin: {back2} of {tried} back on the road by itself, the rest left to you, {wrong.Count} went wrong{(wrong.Count == 0 ? "" : ":\n      " + string.Join("\n      ", wrong.Take(8)))}", wrong.Count == 0 && back2 >= 8);

        // With nothing to do it still answers in full: null in the panel stopped the whole window (found by the smoke drive).
        {
            var idle = new BackOut();
            var at = Solo.Straight(default, new(0, -1));
            BackView V(bool allowed, bool you, double now) => new(now, allowed, you, "", 5f, 1, Solo, at, 0f, 0, 999, false, 99f, false, -0.155f, 0f, () => null);
            check("nothing to do: no wish, but a panel text", new[] { idle.Step(V(true, false, 1)), idle.Step(V(false, false, 2)), idle.Step(V(true, true, 3)), idle.Step(V(true, false, 4) with { At = Array.Empty<RigPose>() }) }
                .All(q => q is { Panel: "", Steer: null, Hold: null, Order: null, Note: null }));
        }

        // Boxes against each other.
        var a = new Box(default, new(0, -1), 4f, 1f);
        check("boxes side by side do not touch, and do when they are nearer", !a.Overlaps(new Box(new(2.2f, 0f), new(0, -1), 4f, 1f)) && a.Overlaps(new Box(new(1.9f, 3f), new(0, -1), 4f, 1f)) && a.Overlaps(new Box(new(2.2f, 0f), new(0, -1), 4f, 1f), 0.3f));
        check("a box turned 45 degrees past a corner", !a.Overlaps(new Box(new(3.6f, 6f), Vector2.Normalize(new(1, -1)), 2f, 1f)) && a.Overlaps(new Box(new(1.5f, 4.5f), Vector2.Normalize(new(1, -1)), 3f, 1f)));

        Real(check, Say);
        check($"a search takes {searches.Average():F2} s, at most {searches.Max():F1} s", searches.Max() < 20);
        Sweep(check, int.TryParse(Environment.GetEnvironmentVariable("BACKOUT_SWEEP"), out int many) ? many : 40);
    }

    // Any road, any block: it may leave it to you, but it must never touch anything, and never end up beside the road.
    private static void Sweep(Action<string, bool> check, int many)
    {
        int past = 0, left = 0, clear = 0;
        var bad = new List<string>();
        float most = 0f, least = 9f;
        Parallel.For(0, many, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(2, Environment.ProcessorCount / 2) }, i =>
        {
            var random = new Random(1000 + i);
            float F(float a, float b) => a + (float)random.NextDouble() * (b - a);
            // A road that bends to and fro, down to 40 m radius.
            var route = new List<Vector3>();
            float heading = 0f, bend = 0f, to = 0f;
            Vector2 p = default;
            for (int k = 0; k < 150; k++)
            {
                if (k % 15 == 0) to = random.Next(3) == 0 ? 0f : F(-0.025f, 0.025f);
                bend += Math.Clamp(to - bend, -0.004f, 0.004f);
                heading += bend * 2f;
                p += new Vector2(MathF.Sin(heading), -MathF.Cos(heading)) * 2f;
                route.Add(new(p.X, 0f, p.Y));
            }
            var all = new List<Column>();
            void Block(int at, float side, float length, float wide, float turn)
            {
                Vector2 c = new(route[at].X, route[at].Z), f = Vector2.Normalize(new Vector2(route[at + 1].X, route[at + 1].Z) - c), r = new(-f.Y, f.X);
                c += r * side;
                var (s, k) = MathF.SinCos(turn);
                (f, r) = (f * k + r * s, r * k - f * s);
                Vector2[] q = { c - r * wide / 2f, c + r * wide / 2f, c + r * wide / 2f + f * length, c - r * wide / 2f + f * length };
                for (int e = 0; e < 4; e++)
                {
                    int n = Math.Max(1, (int)(Vector2.Distance(q[e], q[(e + 1) % 4]) / 0.08f));
                    for (int m = 0; m < n; m++) { var w = Vector2.Lerp(q[e], q[(e + 1) % 4], (float)m / n); all.Add(new Column(w.X, w.Y, 0f, 3f)); }
                }
            }
            Block(random.Next(30, 60), F(-2.5f, 2.5f), F(1f, 14f), F(0.5f, 4f), F(-0.5f, 0.5f));
            for (int k = random.Next(4); k > 0; k--) Block(random.Next(20, 90), F(3f, 7f) * (random.Next(2) * 2 - 1), F(1f, 25f), F(0.3f, 2f), F(-0.2f, 0.2f));
            var course = new Course($"road {i}", i % 2 == 0 ? Semi : Solo, route.ToArray(), new ObstacleField(all), ObstacleField.Empty, Array.Empty<RealWay>()) { Aside = F(-0.5f, 0.5f) };
            var r2 = Drive(course);
            lock (bad)
            {
                if (r2.Notes.Count == 0) clear++; else if (r2.Past) past++; else left++;
                if (r2.Past) { most = MathF.Max(most, r2.Back); least = MathF.Min(least, r2.Air); }
                if (r2.Hit != "" || (r2.Past && (MathF.Abs(r2.Off) > 1f || MathF.Abs(r2.Angle) > 12f)) || r2.Notes.Any(n => n.Contains("does not get on") || n.Contains("off the line") || n.Contains("too long") || n.Contains("folds")))
                    bad.Add($"road {i}{(i % 2 == 0 ? " with trailer" : "")}: hit '{r2.Hit}', ends {r2.Off:F1} m, {r2.Angle:F0} deg; {string.Join(" | ", r2.Notes)}");
            }
        });
        check($"{many} random blocked roads: {past} passed, {left} left to you, {clear} not blocked; at most {most:F0} m back, at least {least:F2} m of air; {bad.Count} went wrong{(bad.Count == 0 ? "" : ":\n      " + string.Join("\n      ", bad.Take(12)))}", bad.Count == 0 && past > many / 5);
    }

    /// <summary>The border post of 23 Dec 07:28, with the route as ETS2LA had it: straight through the island with the booths.</summary>
    public static Course? Border(RigModel rig)
    {
        string game = GameFolder.Path;
        if (!Directory.Exists(game)) return null;
        using var files = SceneFiles.Open(game, null);
        var loader = new SceneLoader(files);
        Vector2 centre = new(-7440f, 26625f);
        List<Column[]> hard = new(), rails = new();
        foreach (var s in loader.Solids(centre, 130f)) if (!s.Loose) (s.Kind == "railing" ? rails : hard).Add(s.Columns);
        var ways = loader.Around(centre, 160f).OfType<TruckLib.ScsMap.Trajectory>().Select(RealWay.Read).OfType<RealWay>().ToList();
        var route = Route.Select(p => new Vector3(p.X, 59f, p.Z)).ToArray();
        return new Course("border post", rig, route, ObstacleField.Join(hard), ObstacleField.Join(rails), ways);
    }

    private static readonly (float X, float Z)[] Route =
    {
        (-7561.2f, 26710.5f), (-7559.4f, 26709.8f), (-7557.7f, 26709.1f), (-7556.0f, 26708.2f), (-7554.4f, 26707.3f), (-7552.7f, 26706.2f),
        (-7551.1f, 26705.1f), (-7549.6f, 26704.0f), (-7548.1f, 26702.7f), (-7546.6f, 26701.5f), (-7545.0f, 26700.2f), (-7543.5f, 26698.8f),
        (-7542.0f, 26697.5f), (-7540.5f, 26696.2f), (-7539.0f, 26695.0f), (-7537.4f, 26693.7f), (-7535.9f, 26692.3f), (-7534.4f, 26691.0f),
        (-7532.9f, 26689.8f), (-7531.4f, 26688.4f), (-7529.8f, 26687.1f), (-7528.3f, 26685.8f), (-7526.8f, 26684.5f), (-7525.3f, 26683.2f),
        (-7523.8f, 26681.9f), (-7522.2f, 26680.6f), (-7520.7f, 26679.3f), (-7519.2f, 26678.0f), (-7517.7f, 26676.7f), (-7516.2f, 26675.4f),
        (-7514.6f, 26674.1f), (-7513.1f, 26672.8f), (-7511.6f, 26671.5f), (-7510.1f, 26670.2f), (-7508.6f, 26668.9f), (-7507.0f, 26667.6f),
        (-7505.4f, 26666.3f), (-7503.8f, 26665.1f), (-7502.2f, 26663.8f), (-7500.6f, 26662.6f), (-7499.0f, 26661.5f), (-7497.3f, 26660.3f),
        (-7495.6f, 26659.1f), (-7494.0f, 26658.0f), (-7492.3f, 26656.9f), (-7490.6f, 26655.8f), (-7488.9f, 26654.8f), (-7487.1f, 26653.7f),
        (-7485.4f, 26652.7f), (-7483.7f, 26651.7f), (-7481.9f, 26650.7f), (-7480.2f, 26649.7f), (-7478.4f, 26648.7f), (-7476.6f, 26647.7f),
        (-7474.9f, 26646.8f), (-7473.1f, 26645.8f), (-7471.3f, 26644.9f), (-7469.5f, 26644.0f), (-7467.7f, 26643.0f), (-7465.9f, 26642.1f),
        (-7464.1f, 26641.2f), (-7462.4f, 26640.2f), (-7460.6f, 26639.3f), (-7458.8f, 26638.4f), (-7457.0f, 26637.5f), (-7455.2f, 26636.6f),
        (-7453.4f, 26635.7f), (-7451.6f, 26634.7f), (-7449.9f, 26633.8f), (-7448.1f, 26632.9f), (-7446.3f, 26631.9f), (-7444.6f, 26631.0f),
        (-7442.8f, 26630.0f), (-7441.1f, 26629.1f), (-7439.4f, 26628.1f), (-7437.6f, 26627.1f), (-7435.9f, 26626.1f), (-7434.2f, 26625.1f),
        (-7432.5f, 26624.1f), (-7430.9f, 26623.0f), (-7429.2f, 26622.0f), (-7427.5f, 26620.9f), (-7425.9f, 26619.8f), (-7424.3f, 26618.7f),
        (-7422.6f, 26617.6f), (-7421.1f, 26616.5f), (-7419.5f, 26615.3f), (-7417.9f, 26614.1f), (-7416.4f, 26612.9f), (-7414.9f, 26611.7f),
        (-7413.4f, 26610.4f), (-7411.9f, 26609.2f), (-7410.6f, 26607.8f), (-7409.2f, 26606.5f), (-7408.0f, 26605.1f), (-7406.8f, 26603.7f),
        (-7405.7f, 26602.2f), (-7404.6f, 26600.6f), (-7403.6f, 26599.1f), (-7402.6f, 26597.5f), (-7401.7f, 26595.8f), (-7400.8f, 26594.1f),
        (-7400.0f, 26592.4f), (-7399.2f, 26590.7f), (-7398.5f, 26588.9f), (-7397.8f, 26587.1f), (-7397.1f, 26585.3f), (-7396.6f, 26583.4f),
        (-7396.0f, 26581.5f), (-7395.5f, 26579.7f), (-7395.0f, 26577.7f), (-7394.6f, 26575.8f), (-7394.2f, 26573.8f), (-7393.8f, 26571.9f),
        (-7393.5f, 26569.9f), (-7393.2f, 26567.9f), (-7392.9f, 26566.0f), (-7392.7f, 26564.0f), (-7392.5f, 26562.0f), (-7392.4f, 26560.0f),
        (-7392.2f, 26558.0f), (-7392.1f, 26556.0f), (-7392.0f, 26554.0f), (-7392.0f, 26552.0f), (-7391.9f, 26550.0f), (-7391.9f, 26548.0f),
        (-7391.8f, 26545.9f), (-7391.6f, 26543.8f), (-7391.5f, 26541.8f), (-7391.3f, 26539.8f), (-7391.0f, 26537.7f), (-7390.7f, 26535.7f),
        (-7390.4f, 26533.6f), (-7390.0f, 26531.6f), (-7389.5f, 26529.6f), (-7389.1f, 26527.6f), (-7388.5f, 26525.6f), (-7388.0f, 26523.6f),
        (-7387.4f, 26521.6f), (-7386.7f, 26519.7f), (-7386.0f, 26517.7f), (-7385.3f, 26515.8f), (-7384.5f, 26513.9f), (-7383.7f, 26512.0f),
        (-7382.8f, 26510.2f), (-7381.9f, 26508.3f), (-7380.9f, 26506.5f), (-7379.9f, 26504.8f), (-7378.9f, 26503.0f), (-7377.8f, 26501.3f),
        (-7376.6f, 26499.6f), (-7375.4f, 26497.9f), (-7374.2f, 26496.3f), (-7372.9f, 26494.7f), (-7371.5f, 26493.1f), (-7370.2f, 26491.6f),
        (-7368.7f, 26490.2f), (-7367.2f, 26488.7f), (-7365.7f, 26487.3f), (-7364.2f, 26486.0f), (-7362.7f, 26484.7f), (-7361.2f, 26483.4f),
        (-7359.7f, 26482.1f), (-7358.2f, 26480.7f), (-7356.8f, 26479.4f), (-7355.3f, 26478.0f), (-7353.9f, 26476.7f), (-7352.4f, 26475.3f),
        (-7351.0f, 26473.9f), (-7349.9f, 26472.9f), (-7348.1f, 26471.2f), (-7346.7f, 26469.8f), (-7345.3f, 26468.4f), (-7343.9f, 26467.0f),
        (-7342.5f, 26465.5f), (-7341.1f, 26464.1f), (-7339.8f, 26462.7f), (-7338.4f, 26461.2f), (-7337.0f, 26459.8f), (-7335.7f, 26458.3f),
        (-7334.4f, 26456.9f), (-7333.0f, 26455.4f), (-7331.7f, 26454.0f), (-7330.4f, 26452.5f), (-7329.1f, 26451.0f), (-7327.8f, 26449.5f),
        (-7326.5f, 26448.0f), (-7325.2f, 26446.5f), (-7323.9f, 26445.0f), (-7322.6f, 26443.4f), (-7321.4f, 26441.9f), (-7320.1f, 26440.4f),
        (-7318.9f, 26438.8f), (-7317.6f, 26437.3f), (-7316.4f, 26435.7f), (-7315.2f, 26434.2f), (-7313.9f, 26432.6f), (-7312.8f, 26431.0f),
        (-7311.6f, 26429.5f), (-7310.4f, 26427.9f), (-7309.2f, 26426.3f), (-7308.0f, 26424.7f), (-7306.8f, 26423.1f), (-7305.7f, 26421.5f),
        (-7304.5f, 26419.9f), (-7303.4f, 26418.3f), (-7302.2f, 26416.6f), (-7301.1f, 26415.0f), (-7300.0f, 26413.4f), (-7298.9f, 26411.7f),
        (-7297.8f, 26410.1f),
    };

    private static void Real(Action<string, bool> check, Action<string, Ran, bool, string> say)
    {
        foreach (var (name, rig) in new[] { ("truck", Solo), ("truck and trailer", Semi) })
        {
            if (Border(rig) is not { } course) { check("border post: SKIPPED, the game's files are not here", true); return; }
            var r = Drive(course);
            if (Environment.GetEnvironmentVariable("BACKOUT_TRACK") is { Length: > 0 } to)
                File.WriteAllLines(Path.Combine(to, $"back-{rig.Count}.txt"), course.Route.Select(p => $"O {p.X:F1} {p.Z:F1}").Concat(r.Way.Select(p => $"N {p.Nose.X:F1} {p.Nose.Y:F1} {p.Tail.X:F1} {p.Tail.Y:F1}")).Concat(r.Notes.Select(n => "#" + n)));
            say($"{name}, border post", r, r.Past && r.Hit == "" && r.Back > 2f && MathF.Abs(r.Off) < 0.6f && MathF.Abs(r.Angle) < 6f, "backs off the island and takes the lane beside it");
        }
    }
}
