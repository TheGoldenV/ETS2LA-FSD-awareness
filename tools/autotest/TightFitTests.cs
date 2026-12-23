using System.Diagnostics;
using System.Numerics;
using Autonomy;

/// <summary>
///  The rig model against the textbook, and the tight fit planner on made-up places. Whether a plan really fits is judged apart
///  from the planner: the rig is driven along the points it gave, and every box is held against every column.
/// </summary>
static class TightFitTests
{
    // 16.5 m combination, drives north (z falls) from the origin unless turned.
    static RigModel Semi(float trailerHalf = 1.275f) => new(RigUnit.Truck(4.8f, 1f, 1.275f), RigUnit.Trailer(7.7f, 1.6f, 12.1f, trailerHalf));
    static readonly Vector2 North = new(0, -1);

    sealed class Place
    {
        public readonly List<Column> Columns = new();
        public Func<Vector2, Vector2> Turn = p => p;
        public Place Pole(float x, float ahead, float lo = 0f, float hi = 3f) => Wall(x, ahead, x, ahead, lo, hi);
        public Place Wall(float x0, float a0, float x1, float a1, float lo = 0f, float hi = 3f)
        {
            Vector2 p = new(x0, -a0), q = new(x1, -a1);
            int n = Math.Max(1, (int)(Vector2.Distance(p, q) / 0.08f));
            for (int i = 0; i <= n; i++) { var r = Turn(Vector2.Lerp(p, q, (float)i / n)); Columns.Add(new Column(r.X, r.Y, lo, hi)); }
            return this;
        }
        /// <summary>A booth island: a hollow box, as the game's files give them.</summary>
        public Place Island(float x0, float x1, float a0, float a1) => Wall(x0, a0, x1, a0).Wall(x1, a0, x1, a1).Wall(x1, a1, x0, a1).Wall(x0, a1, x0, a0);
        public ObstacleField Field => new(Columns);
    }

    static Vector3[] Line(float length, Func<float, float> x, float step = 1.5f, float from = 0f) =>
        Enumerable.Range(0, (int)((length - from) / step) + 1).Select(i => from + i * step).Select(s => new Vector3(x(s), 0, -s)).ToArray();

    // Straight ahead, then a quarter turn (side: -1 left, 1 right), then straight again.
    static Vector3[] Corner(float before, float radius, float after, int side, float step = 1f)
    {
        var p = new List<Vector3>();
        for (float s = 0; s < before; s += step) p.Add(new(0, 0, -s));
        float arc = radius * MathF.PI / 2f;
        for (float s = 0; s < arc; s += step) p.Add(new(side * radius * (1f - MathF.Cos(s / radius)), 0, -before - radius * MathF.Sin(s / radius)));
        for (float s = 0; s < after; s += step) p.Add(new(side * (radius + s), 0, -before - radius));
        return p.ToArray();
    }

    static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
    static TightInput Ask(Vector3[] path, RigModel rig, ObstacleField field, float speed = 3f) => new()
    { Path = path, Rig = rig, Poses = rig.Straight(Flat(path[0]), Vector2.Normalize(Flat(path[1]) - Flat(path[0]))), Field = field, Speed = speed };

    /// <summary>The least air along a line for the whole rig, from the boxes and the field alone. Until: only so many metres of it.</summary>
    static float Air(Vector3[] path, RigModel rig, IReadOnlyList<RigPose> poses, ObstacleField field, float until = 1e9f, int unit = -1)
    {
        var fine = Fine(path, until);
        float least = 3f;
        var steps = rig.Simulate(fine, poses);
        for (int i = 0; i < steps.Length; i++)
            for (int u = 0; u < rig.Count; u++)
                if (unit < 0 || u == unit) { var (l, r) = field.Room(steps[i][u], 0f); least = MathF.Min(least, MathF.Min(l, r)); }
        return least;
    }

    static Vector2[] Fine(Vector3[] path, float until = 1e9f)
    {
        var fine = new List<Vector2> { Flat(path[0]) };
        float run = 0f;
        for (int i = 1; i < path.Length && run < until; i++)
        {
            Vector2 a = Flat(path[i - 1]), b = Flat(path[i]);
            float d = Vector2.Distance(a, b);
            int n = Math.Max(1, (int)MathF.Ceiling(d / 0.5f));
            for (int k = 1; k <= n && run + d * k / n <= until; k++) fine.Add(Vector2.Lerp(a, b, (float)k / n));
            run += d;
        }
        return fine.ToArray();
    }

    // Sharpest bend of a line, measured over 4 m.
    static float Sharpest(Vector3[] path, float from = 0f, float to = 1e9f)
    {
        var p = Fine(path);
        float most = 0f;
        for (int i = 4; i + 4 < p.Length; i++)
        {
            if (i * 0.5f < from || i * 0.5f > to) continue;
            Vector2 a = p[i] - p[i - 4], b = p[i + 4] - p[i];
            most = MathF.Max(most, 2f * MathF.Abs(a.X * b.Y - a.Y * b.X) / (a.Length() * b.Length() * (a + b).Length()));
        }
        return most;
    }

    static bool Sound(TightPlan p) =>
        p.Path.All(v => float.IsFinite(v.X + v.Y + v.Z)) && p.Offset.All(float.IsFinite) && p.Speeds.All(float.IsFinite) && p.Air.All(float.IsFinite) && p.Along.All(float.IsFinite)
        && p.Swept.All(s => float.IsFinite(s.Left.X + s.Left.Z + s.Right.X + s.Right.Z)) && p.Ghost.All(b => float.IsFinite(b.Centre.X + b.Centre.Y + b.Forward.X))
        && p.Offset.Length == p.Path.Length && p.Speeds.Length == p.Path.Length && p.Along.Length == p.Path.Length && p.Swept.Length == p.Path.Length
        && (p.Pinch == null || float.IsFinite(p.Pinch.Left + p.Pinch.Right + p.Pinch.Ahead + p.Pinch.At.X));

    static float Bend(float s, float at, float over) { float t = Math.Clamp((s - at) / over, 0f, 1f); return t * t * (3f - 2f * t); }

    public static void Run(Action<string, bool> check)
    {
        Model(check);
        Places(check);
        Corners(check);
        Starts(check);
        Steady(check);
        Steered(check);
        Odd(check);
        Time(check);
    }

    static void Model(Action<string, bool> check)
    {
        // Steady circle: every axle runs on radius² = radius of what pulls it² - its length².
        foreach (int side in new[] { -1, 1 })
        {
            var rig = new RigModel(RigUnit.Truck(4.8f, 1f, 1.275f, 0.6f), RigUnit.Trailer(7.7f, 1.6f, 12.1f, 1.275f, 11f), RigUnit.Trailer(6f, 1f, 8f, 1.275f));
            const float R = 16f;
            var circle = Enumerable.Range(0, 1200).Select(i => i * 0.25f / R).Select(a => new Vector2(side * R * (1f - MathF.Cos(a)), -R * MathF.Sin(a))).ToArray();
            var poses = rig.Straight(circle[0], North);
            foreach (var p in circle) rig.Step(poses, p);
            Vector2 middle = new(side * R, 0);
            float truck = MathF.Sqrt(R * R - 4.8f * 4.8f), hitch = MathF.Sqrt(truck * truck + 0.6f * 0.6f), first = MathF.Sqrt(hitch * hitch - 7.7f * 7.7f);
            float hook = MathF.Sqrt(first * first + 3.3f * 3.3f), second = MathF.Sqrt(hook * hook - 36f);
            var got = poses.Select(p => Vector2.Distance(p.Axle, middle)).ToArray();
            check($"rig: in a steady {(side < 0 ? "left" : "right")} circle every axle runs where the textbook says ({got[0]:F2} {got[1]:F2} {got[2]:F2} for {truck:F2} {first:F2} {second:F2})",
                MathF.Abs(got[0] - truck) < 0.02f && MathF.Abs(got[1] - first) < 0.02f && MathF.Abs(got[2] - second) < 0.02f);
        }
        {
            var rig = Semi();
            Vector2 End(float step)
            {
                var p = Fine(Corner(20f, 12f, 12f, 1, 0.05f));
                var poses = rig.Straight(p[0], North);
                float run = 0f, next = 0f;
                for (int i = 1; i < p.Length; i++) { run += Vector2.Distance(p[i], p[i - 1]); if (run >= next || i == p.Length - 1) { rig.Step(poses, p[i]); next += step; } }
                return poses[1].Axle;
            }
            float off = Vector2.Distance(End(1f), End(0.05f));
            check($"rig: steps of a metre land where steps of 5 cm do ({off * 100f:F1} cm apart after a corner)", off < 0.06f);
            check($"rig: 16.5 m long ({rig.Length:F1})", MathF.Abs(rig.Length - 16.3f) < 0.3f);
        }
        {
            // Truck heading west (0.25), origin at the front axle; a trailer straight behind it, and a second one behind that.
            var truck = new BlindSpotBeeper.Unit(new Vector3(100, 5, 50), 0.25f, 1.4f, -4.6f) { Hook = -2.9f, Axle = -3.6f };
            var one = new BlindSpotBeeper.Unit(new Vector3(110, 5, 50), 0.25f, 8.6f, -3f) { Hook = 7.1f, Axle = -0.6f };
            var two = new BlindSpotBeeper.Unit(new Vector3(120, 5, 50), 0.25f, 6f, -3f) { Hook = 5f, Axle = 0f };
            var rig = RigModel.From([truck, one, two], [1.275f, 1.75f]);
            var poses = RigModel.Poses([truck, one, two]);
            var u = rig.Units.ToArray();
            check("rig: takes lengths and places over from the game's units, widths from the caller",
                MathF.Abs(u[0].Pull - 5f) < 1e-3f && MathF.Abs(u[0].Rear + 1f) < 1e-3f && MathF.Abs(u[0].Hitch - 0.7f) < 1e-3f && MathF.Abs(u[1].Pull - 7.7f) < 1e-3f
                && MathF.Abs(u[1].Hitch + 4.4f) < 1e-2f && u[1].HalfWidth == 1.75f && u[2].HalfWidth == 1.75f && Vector2.Distance(poses[0].Axle, new(103.6f, 50)) < 1e-3f);
            var box = rig.BoxOf(0, poses[0]);
            check("rig: the truck's box reaches from bumper to tail", Vector2.Distance(box.Centre + box.Forward * box.HalfLength, new(98.6f, 50)) < 1e-3f && MathF.Abs(box.HalfLength - 3f) < 1e-3f);
        }
    }

    static void Places(Action<string, bool> check)
    {
        var rig = Semi();
        var straight = Line(140f, _ => 0f);
        {
            var ask = Ask(straight, rig, new Place().Wall(-2.2f, 0, -2.2f, 140).Wall(2.2f, 0, 2.2f, 140).Field);
            var p = new TightFit().Plan(ask);
            check($"fit: with the wished air on both sides the line stays as it is, point for point ({p.Verdict})",
                p.Verdict == TightVerdict.Clear && p.Path.All(q => straight.Contains(q)) && p.Offset.All(o => o == 0f));
        }
        {
            var empty = new TightFit().Plan(Ask(straight, rig, ObstacleField.Empty));
            check("fit: nothing around: clear, no speed asked for, no tightest spot", empty.Verdict == TightVerdict.Clear && empty.Speeds.All(v => v == TightPlan.NoCap) && empty.Pinch == null && empty.StopAhead == null);
        }
        float bySide = 0f;
        foreach (int side in new[] { 1, -1 })
        {
            // A pole just beside the middle of the line: the short way round is on its other side.
            var field = new Place().Pole(side * 0.9f, 60).Field;
            var ask = Ask(straight, rig, field);
            var p = new TightFit().Plan(ask);
            float air = Air(p.Path, rig, ask.Poses, field), at = p.OffsetAt(60f), end = p.Offset[^1];
            check($"fit: a pole {0.9f * side:F1} m beside the line is passed on its other side ({p.Verdict}, {at:F2} m over, {air:F2} m air, {end:F2} m off at the end)",
                p.Verdict == TightVerdict.Shifted && at * side < -0.7f && at * side > -1.6f && air >= 0.33f && MathF.Abs(end) < 0.08f && Sound(p));
            check($"fit: the line stays put until it has to move ({p.OffsetAt(10f):F2} m at 10 m)", MathF.Abs(p.OffsetAt(10f)) < 0.1f);
            if (side == 1) bySide = at; else check($"fit: the mirrored place gives the mirrored way ({bySide:F2} and {at:F2} m)", MathF.Abs(bySide + at) < 0.05f);
        }
        {
            // The same pole, but a wall closes the short way: 2.4 m between them.
            var field = new Place().Pole(0.9f, 60).Island(-8f, -1.5f, 56, 80).Field;
            var ask = Ask(straight, rig, field);
            var p = new TightFit().Plan(ask);
            float air = Air(p.Path, rig, ask.Poses, field);
            check($"fit: with a wall on the short side it takes the long way round the pole ({p.Verdict}, {p.OffsetAt(60f):F2} m, {air:F2} m air)", p.Verdict == TightVerdict.Shifted && p.OffsetAt(60f) > 2.2f && air >= 0.33f);
            var tied = new TightFit().Plan(ask with { MaxRight = 1f });
            check($"fit: unless the line may not go that far: then it stops before the pole ({tied.Verdict}, stop in {tied.StopAhead:F1} m)",
                tied.Verdict == TightVerdict.Blocked && tied.StopAhead is > 50f and < 60.5f && Air(tied.Path, rig, ask.Poses, field, tied.StopAhead ?? 0f) > 0f && tied.Offset.All(o => o < 1.05f));
            var by = new TightFit().Plan(ask with { Limits = s => s is > 50 and < 70 ? (0.5f, 0.5f) : (3f, 3f) });
            check("fit: limits per place count at their place", by.Offset.Select((o, i) => (o, s: by.Along[i])).All(q => q.s is < 50.5f or > 69.5f || MathF.Abs(q.o) < 0.56f));
        }
        {
            // Toll booths the map puts 1.5 m beside the route: a lane of 3.6 m between islands of 16 m.
            var field = new Place().Island(-3.3f - 1.5f, -1.8f - 1.5f + 0.0f, 50, 66).Island(1.8f - 1.5f, 3.3f - 1.5f, 50, 66).Field;
            var ask = Ask(straight, rig, field);
            var p = new TightFit().Plan(ask);
            float air = Air(p.Path, rig, ask.Poses, field), mid = p.OffsetAt(58f);
            check($"fit: a booth lane 1.5 m left of the route is met in its middle ({p.Verdict}, {mid:F2} m, {air:F2} m air)", p.Verdict == TightVerdict.Shifted && MathF.Abs(mid + 1.5f) < 0.12f && air > 0.4f);
            check($"fit: and slowly ({p.Speeds[(int)58] * 3.6f:F0} km/h in it, {p.Speeds[0] * 3.6f:F0} allowed now)", p.Speeds[Array.FindIndex(p.Along, s => s >= 58f)] * 3.6f is > 20 and < 45 && p.Speeds[0] > p.Speeds[Array.FindIndex(p.Along, s => s >= 58f)] + 3f);
        }
        foreach (var (gap, want) in new[] { (3.0f, TightVerdict.Tight), (2.5f, TightVerdict.Blocked) })
        {
            var field = new Place().Island(-4f, -gap / 2 + 0.6f, 60, 75).Island(gap / 2 + 0.6f, 4f, 60, 75).Wall(-12, 60, -4, 60).Wall(4, 60, 12, 60).Field;
            var ask = Ask(straight, rig, field);
            var p = new TightFit().Plan(ask);
            if (want == TightVerdict.Tight)
            {
                float air = Air(p.Path, rig, ask.Poses, field);
                check($"fit: a gap of {gap:F1} m fits with less than the wish: tight, through its middle, near walking pace ({p.Verdict}, {air:F2} m air, {p.Speeds.Min() * 3.6f:F0} km/h)",
                    p.Verdict == want && air > 0.12f && p.Speeds.Min() * 3.6f is > 5 and < 14 && p.Pinch is { } q && MathF.Abs(q.Left - q.Right) < 0.12f);
            }
            else
            {
                int at = Array.FindIndex(p.Along, s => s > p.StopAhead + 1f);
                check($"fit: a gap of {gap:F1} m does not: blocked, stops short of it ({p.Verdict}, {p.StopAhead:F1} m, pinch {p.Pinch?.Ahead:F1} m ahead)",
                    p.Verdict == want && p.StopAhead is > 57f and < 60.1f && p.Speeds[at] == 0f && Air(p.Path, rig, ask.Poses, field, p.StopAhead ?? 0f) > 0f);
            }
        }
        {
            // The route weaves, the way through is straight.
            var weave = Line(140f, s => 1.3f * MathF.Sin((s - 30f) * MathF.Tau / 36f) * Bend(s, 25f, 10f) * (1f - Bend(s, 85f, 10f)));
            var field = new Place().Wall(-1.9f, 40, -1.9f, 85).Wall(1.9f, 40, 1.9f, 85).Field;
            var ask = Ask(weave, rig, field);
            var p = new TightFit().Plan(ask);
            float before = Air(weave, rig, ask.Poses, field), air = Air(p.Path, rig, ask.Poses, field), side = p.Path.Where(q => q.Z is < -44 and > -84).Max(q => MathF.Abs(q.X));
            check($"fit: a weaving line comes out nearly straight in a straight gap ({p.Verdict}, at most {side:F2} m off the middle for 1.30, air {before:F2} to {air:F2} m)", p.Verdict == TightVerdict.Shifted && side < 0.22f && air >= 0.33f);
        }
        {
            // The trailer's load is 3.5 m wide: the truck alone would pass.
            var wide = Semi(1.75f);
            var field = new Place().Wall(-1.75f, 50, -1.75f, 60).Field;
            var ask = Ask(straight, wide, field);
            var narrow = new TightFit().Plan(ask with { Rig = rig });
            var p = new TightFit().Plan(ask);
            float air = Air(p.Path, wide, ask.Poses, field);
            check($"fit: a 3.5 m load is given its room where a normal trailer needs none (normal {narrow.Verdict}; wide {p.Verdict}, {p.OffsetAt(58f):F2} m, {air:F2} m air)", narrow.Verdict == TightVerdict.Clear && p.Verdict == TightVerdict.Shifted && air >= 0.33f && p.OffsetAt(58f) is > 0.3f and < 1.2f);
        }
        {
            var parked = new Box(new Vector2(1.6f, -50), Vector2.Normalize(new(0.05f, -1)), 6f, 1.25f);
            var ask = Ask(straight, rig, ObstacleField.Empty) with { Extra = [parked] };
            var p = new TightFit().Plan(ask);
            var solid = new Place();
            for (float a = -6f; a <= 6f; a += 0.1f) foreach (int k in new[] { -1, 1 }) { var q = parked.Centre + parked.Forward * a + parked.Right * (k * 1.25f); solid.Pole(q.X, -q.Y); }
            float air = Air(p.Path, rig, ask.Poses, solid.Field);
            check($"fit: a parked lorry half in the lane is passed like a wall ({p.Verdict}, {p.OffsetAt(50f):F2} m, {air:F2} m air)", p.Verdict == TightVerdict.Shifted && p.OffsetAt(50f) < -1f && air > 0.32f);
        }
        {
            // Uphill 8 %: a sign bridge at 5 m over the road there, and a kerb of 20 cm, both far from the truck's own height.
            var up = straight.Select(q => q with { Y = -q.Z * 0.08f }).ToArray();
            var field = new Place().Pole(0f, 90, 7.2f + 5f, 7.2f + 6f).Pole(0.2f, 80, 6.4f - 1f, 6.4f + 0.2f).Field;
            var p = new TightFit().Plan(Ask(up, rig, field));
            var real = new TightFit().Plan(Ask(up, rig, new Place().Pole(0.9f, 90, 7.2f, 7.2f + 1f).Field));
            check($"fit: on a slope heights count from the road there ({p.Verdict}, and {real.Verdict} for a real bollard)", p.Verdict == TightVerdict.Clear && real.Verdict == TightVerdict.Shifted && MathF.Abs(real.Path[40].Y - 0.08f * real.Along[40]) < 0.05f);
        }
        {
            // Fast: the shift must be a gentle one.
            var field = new Place().Pole(0.9f, 100).Field;
            var ask = Ask(straight, rig, field, 60f / 3.6f);
            var p = new TightFit().Plan(ask);
            float worst = 0f;
            for (float s = 2f; s < 110f; s += 2f) { float v = MathF.Sqrt(MathF.Max(MathF.Pow(60f / 3.6f, 2) - 2f * TightFit.Braking * s, 9f)); worst = MathF.Max(worst, v * v * Sharpest(p.Path, s - 1f, s + 1f)); }
            check($"fit: at 60 km/h it goes aside gently ({p.Verdict}, at most {worst:F1} m/s² sideways, {Air(p.Path, rig, ask.Poses, field):F2} m air)", p.Verdict == TightVerdict.Shifted && worst < 1.9f && Air(p.Path, rig, ask.Poses, field) > 0.32f);
        }
    }

    static void Corners(Action<string, bool> check)
    {
        var rig = Semi();
        foreach (int side in new[] { -1, 1 })
        {
            // Quarter turn of 13 m radius, a post inside of it: the truck passes, its trailer does not.
            var path = Corner(50f, 13f, 60f, side);
            float inside = 13f - (13f - 3.6f) * MathF.Cos(MathF.PI / 4f);
            var field = new Place().Pole(side * inside, 50f + 13f - (13f - (13f - 3.6f) * MathF.Sin(MathF.PI / 4f)) + 0f).Field;
            var ask = Ask(path, rig, field) with { MaxLeft = 4f, MaxRight = 4f };
            float truckOnly = Air(path, rig, ask.Poses, field, 1e9f, 0), before = Air(path, rig, ask.Poses, field);
            var p = new TightFit().Plan(ask);
            float air = Air(p.Path, rig, ask.Poses, field), sharp = Sharpest(p.Path), swing = p.Offset.Select((o, i) => (o, i)).Where(q => p.Along[q.i] is > 30 and < 62).Max(q => -side * q.o);
            check($"corner to the {(side < 0 ? "left" : "right")}: only the trailer would hit the post inside ({truckOnly:F2} m for the truck, {before:F2} for all); it swings {swing:F1} m wide and clears it ({p.Verdict}, {air:F2} m, sharpest 1/{1f / sharp:F1} m)",
                truckOnly > 0.35f && before < 0f && p.Verdict == TightVerdict.Shifted && air >= 0.32f && swing > 0.4f && sharp < 0.132f);
        }
        {
            // A narrow street corner: walls outside as well, 9 m from the inner post.
            var path = Corner(50f, 13f, 60f, 1);
            var field = new Place().Pole(2.9f, 60f).Pole(3.4f, 59.6f).Wall(-3f, 0, -3f, 66.5f).Wall(-3f, 66.5f, 60f, 66.5f).Field;
            var ask = Ask(path, rig, field) with { MaxLeft = 4f, MaxRight = 4f };
            var p = new TightFit().Plan(ask);
            float before = Air(path, rig, ask.Poses, field), air = Air(p.Path, rig, ask.Poses, field);
            check($"corner: uses the room outside without touching the wall there (air {before:F2} to {air:F2} m, {p.Verdict})", before < 0f && air > 0.2f && p.Verdict is TightVerdict.Shifted or TightVerdict.Tight);
        }
        {
            var path = Corner(50f, 13f, 60f, 1);
            var p = new TightFit().Plan(Ask(path, rig, ObstacleField.Empty));
            int i = Array.FindIndex(p.Along, s => s > 66f);
            float left = Vector3.Distance(p.Swept[i].Left, p.Path[i]), right = Vector3.Distance(p.Swept[i].Right, p.Path[i]);
            check($"corner: the swept outline shows the trailer cutting in ({left:F1} m left, {right:F1} m right of the line)", left is > 1.2f and < 1.8f && right is > 3.2f and < 5.5f);
        }
    }

    static void Starts(Action<string, bool> check)
    {
        var rig = Semi();
        var straight = Line(140f, _ => 0f);
        var field = new Place().Pole(0.9f, 60).Field;
        {
            Vector2 way = Vector2.Normalize(new(-0.12f, -1f));
            var ask = Ask(straight, rig, field) with { Poses = rig.Straight(new(1.4f, -6f), way), Curvature = 0f };
            var p = new TightFit().Plan(ask);
            Vector2 first = Vector2.Normalize(Flat(p.Path[1]) - Flat(p.Path[0]));
            check($"start: 1.4 m beside the line and pointing across it, the way starts at the truck and the way it points ({Vector2.Distance(Flat(p.Path[0]), new(1.4f, -6f)) * 100f:F0} cm, {MathF.Acos(MathF.Min(1f, Vector2.Dot(first, way))) * 57.3f:F1}°)",
                Vector2.Distance(Flat(p.Path[0]), new(1.4f, -6f)) < 0.02f && Vector2.Dot(first, way) > 0.9995f && Air(p.Path, rig, ask.Poses, field) > 0.32f && MathF.Abs(p.Offset[^1]) < 0.08f && MathF.Abs(p.Offset[0] - 1.4f) < 0.05f);
        }
        {
            // The path starts 16 m behind the truck, and further on comes back past it the other way.
            var u = Line(56f, _ => 0f).Select(q => q with { Z = q.Z + 16f }).Concat(Enumerable.Range(1, 12).Select(i => new Vector3(12f - 12f * MathF.Cos(i * MathF.PI / 12), 0, -40f - 12f * MathF.Sin(i * MathF.PI / 12)))).Concat(Enumerable.Range(1, 40).Select(i => new Vector3(24f, 0, -40f + 1.5f * i))).ToArray();
            var ask = Ask(u, rig, new Place().Pole(24.9f, 20f).Field) with { Poses = rig.Straight(new(0, 0), North) };
            var p = new TightFit().Plan(ask);
            check($"start: finds its own place on a path that starts behind it and comes back past it ({p.Verdict}, first point {p.Path[0].X:F1}, {p.Path[0].Z:F1})", Vector2.Distance(Flat(p.Path[0]), default) < 0.1f && p.Verdict == TightVerdict.Shifted && Sound(p) && Air(p.Path, rig, ask.Poses, ask.Field) > 0.3f);
        }
        {
            // Its left side stands 10 cm inside a rail that runs on for a while: get away from it, do not freeze.
            var rail = new Place().Wall(-1.175f, -10, -1.175f, 60).Field;
            var ask = Ask(straight, rig, rail);
            var p = new TightFit().Plan(ask);
            float later = 3f;
            var run = rig.Simulate(Fine(p.Path), ask.Poses);
            for (int i = 60; i < run.Length; i++) for (int k = 0; k < 2; k++) later = MathF.Min(later, rail.Room(run[i][k], 0f).Left);
            check($"start: already touching a rail, it steers away from it ({p.Verdict}, touching {p.Touching}, {p.OffsetAt(20f):F2} m over after 20 m, {later:F2} m air after 30)", p.Touching && p.Verdict != TightVerdict.Blocked && p.OffsetAt(20f) > 0.2f && later > 0.3f);
        }
    }

    static void Steady(Action<string, bool> check)
    {
        // Drives past an almost even choice, planning ten times a second, the path cut up differently each time.
        var rig = Semi();
        var place = new Place().Pole(0.08f, 70).Island(-4.6f, -3.4f + 0.2f, 95, 110).Island(0.7f, 2f, 95, 110);
        var field = place.Field;
        var fit = new TightFit();
        var poses = rig.Straight(default, North);
        TightPlan? last = null;
        int flips = 0, sideWas = 0, ticks = 0;
        float least = 3f, jitter = 0f, jitterNear = 0f, jump = 0f;
        for (float done = 0f; done < 125f; done += 0.4f)
        {
            float phase = ticks * 0.37f % 1.5f;
            var path = Line(230f, _ => 0f, 1.5f, phase - 1.5f + MathF.Floor(MathF.Max(done - 12f, 0f)));
            var p = fit.Plan(new TightInput { Path = path, Rig = rig, Poses = poses, Field = field, Speed = 4f, Previous = last });
            float front = -poses[0].At(4.8f).Y;
            if (front < 66f && p.Verdict != TightVerdict.Clear)
            {
                int side = Math.Sign(p.OffsetAt(70f - front));
                if (sideWas != 0 && side != sideWas) flips++;
                sideWas = side;
            }
            if (last != null && last.Verdict == p.Verdict && p.Verdict != TightVerdict.Clear)
                for (float s = 1f; s < 60f; s += 1f)
                {
                    float d = MathF.Abs(p.OffsetAt(s) - last.OffsetAt(s + 0.4f));
                    jitter = MathF.Max(jitter, d);
                    if (s < 15f) jitterNear = MathF.Max(jitterNear, d);
                }
            // The truck follows: its front 0.4 m on along the plan, with an error of up to 4 cm.
            Vector2 now = poses[0].At(4.8f), aim = Point(p, 0.4f) + new Vector2(0.04f * MathF.Sin(ticks * 0.21f), 0f) * 0.2f;
            jump = MathF.Max(jump, MathF.Abs(aim.X - now.X));
            rig.Step(poses, aim);
            for (int k = 0; k < 2; k++) { var (l, r) = field.Room(rig.BoxOf(k, poses[k]), 0f); least = MathF.Min(least, MathF.Min(l, r)); }
            last = p;
            ticks++;
        }
        check($"steady: {ticks} plans past an even choice and into a booth: no change of side ({flips}), {least:F2} m air as driven", flips == 0 && least > 0.28f);
        check($"steady: the line holds still in the world ({jitterNear * 100f:F1} cm from one plan to the next within 15 m, {jitter * 100f:F1} cm within 60 m)", jitterNear < 0.05f && jitter < 0.25f);

        static Vector2 Point(TightPlan p, float s)
        {
            for (int i = 0; i + 1 < p.Path.Length; i++)
            {
                float d = Vector2.Distance(Flat(p.Path[i]), Flat(p.Path[i + 1]));
                if (s <= d) return Vector2.Lerp(Flat(p.Path[i]), Flat(p.Path[i + 1]), s / d);
                s -= d;
            }
            return Flat(p.Path[^1]);
        }
    }

    /// <summary>
    ///  A truck that is really steered by the plan: its wheels follow 0.3 s late, it slows down as planned, there is a new plan
    ///  every 0.2 s and a steering command every 0.05 s. Gives how far the front came off its plan, and the least air of any part.
    /// </summary>
    static (float Off, float Air, float Front, TightPlan Last) Drive(Vector3[] route, RigModel rig, ObstacleField field, float speed, float seconds, RigPose[]? from = null, Func<TightPlan>? plan = null, float skip = 0f)
    {
        var fit = new TightFit();
        var poses = from?.ToArray() ?? rig.Straight(Flat(route[0]), Vector2.Normalize(Flat(route[1]) - Flat(route[0])));
        float pull = rig.Units[0].Pull, c = 0f, want = 0f, v = speed, off = 0f, least = 3f, gone = 0f;
        TightPlan? p = null;
        const float dt = 0.01f;
        for (int k = 0; k < seconds / dt; k++)
        {
            if (k % 20 == 0) p = plan?.Invoke() ?? fit.Plan(new TightInput { Path = route, Rig = rig, Poses = poses, Field = field, Speed = v, Previous = p });
            Vector2 nose = poses[0].At(pull), f = poses[0].Forward, side = new(-f.Y, f.X);
            var (beside, at) = Beside(p!.Path, nose);
            if (k % 5 == 0)
            {
                want = p.Steer(rig, poses[0], v);
                if (gone >= skip) off = MathF.Max(off, beside);
                for (int u = 0; u < rig.Count; u++) { var (l, r) = field.Room(rig.BoxOf(u, poses[u]), 0f); least = MathF.Min(least, MathF.Min(l, r)); }
            }
            if (Vector2.Distance(nose, Flat(p.Path[^1])) < 6f) break;
            float cap = p.Speeds.Length == 0 ? speed : p.Speeds[Math.Min(at + 1, p.Speeds.Length - 1)];
            v = MathF.Max(Math.Clamp(MathF.Min(cap, speed), v - 2f * dt, v + dt), 0f);
            c += (want - c) * dt / 0.3f;
            float a = MathF.Atan(pull * c), step = v * dt * MathF.Sqrt(1f + pull * c * pull * c);
            gone += step;
            if (v > 0f) rig.Step(poses, nose + (f * MathF.Cos(a) + side * MathF.Sin(a)) * step);
        }
        return (off, least, -poses[0].At(pull).Y, p!);

        static (float, int) Beside(Vector3[] line, Vector2 p)
        {
            float best = float.MaxValue;
            int at = 0;
            for (int i = 0; i + 1 < line.Length; i++)
            {
                Vector2 a = Flat(line[i]), d = Flat(line[i + 1]) - a;
                float t = Vector2.Dot(p - a, d) / MathF.Max(d.LengthSquared(), 1e-6f), away = Vector2.Distance(p, a + d * Math.Clamp(t, i == 0 ? -1e3f : 0f, 1f));
                if (away < best) (best, at) = (away, i);
            }
            return (best, at);
        }
    }

    static void Steered(Action<string, bool> check)
    {
        var rig = Semi();
        // A steady bend to either side, long enough to settle.
        foreach (var (side, r, v) in new[] { (1, 12f, 3f), (-1, 25f, 5f), (1, 80f, 10f) })
        {
            var bend = Corner(20f, r, 60f, side, 0.5f);
            var fixedLine = new TightPlan { Path = bend };
            float off = Drive(bend, rig, ObstacleField.Empty, v, 60f, plan: () => fixedLine).Off;
            check($"steered: a sudden bend of {r:F0} m to the {(side > 0 ? "right" : "left")} at {v * 3.6f:F0} km/h: the front stays within {off:F2} m of the line", off < 0.15f);
        }
        var straight = Line(80f, _ => 0f);
        var line = new TightPlan { Path = straight };
        var end = rig.Straight(new(1.5f, -2f), North);
        float left = Drive(straight, rig, ObstacleField.Empty, 4f, 60f, end, () => line, 25f).Off;
        check($"steered: 1.5 m beside the line it is back on it after 25 m ({left:F2} m left)", left < 0.1f);
        check("steered: no line, no turn; and to the right is positive",
            new TightPlan().Steer(rig, end[0], 4f) == 0f && line.Steer(rig, rig.Straight(new(-1f, -5f), North)[0], 4f) > 0.01f && line.Steer(rig, end[0], 4f) < -0.01f
            && float.IsFinite(line.Steer(rig, end[0], float.NaN)));

        var pole = new Place().Pole(0.9f, 60).Field;
        var past = Drive(Line(160f, _ => 0f), rig, pole, 5f, 60f);
        check($"steered: past a pole in the way with {past.Air:F2} m of air, {past.Off:F2} m off the plan at most", past.Air > 0.33f && past.Off < 0.12f && past.Front > 120f);
        var booth = new Place().Island(-5f, -0.6f, 60, 75).Island(3.4f, 5f, 60, 75).Field;   // 4 m free, its middle 1.4 m right of the line
        var into = Drive(Line(160f, _ => 0f), rig, booth, 5f, 60f);
        check($"steered: through a booth lane 1.4 m beside the line with {into.Air:F2} m of air", into.Air > 0.33f && into.Front > 120f);
        var corner = new Place().Island(1.9f, 16f, 20f, 27.6f).Field;
        var round = Drive(Corner(30f, 12f, 50f, 1), rig, corner, 3f, 60f);
        check($"steered: round a tight corner the trailer keeps {round.Air:F2} m of the inside", round.Air > 0.25f);
        var wall = new Place().Wall(-30f, 60f, 30f, 60f).Field;
        var stop = Drive(Line(160f, _ => 0f), rig, wall, 5f, 60f);
        check($"steered: a wall across: it stands {60f - stop.Front:F1} m before it", stop.Last.Verdict == TightVerdict.Blocked && 60f - stop.Front is > 0.2f and < 4f);
    }

    static void Odd(Action<string, bool> check)
    {
        var rig = Semi();
        var fit = new TightFit();
        var pole = new Place().Pole(0.5f, 40).Field;
        TightPlan P(Vector3[] path, Func<TightInput, TightInput>? also = null)
        {
            var ask = new TightInput { Path = path, Rig = rig, Poses = rig.Straight(default, North), Field = pole, Speed = 3f };
            return fit.Plan(also == null ? ask : also(ask));
        }
        bool ok = true;
        var none = P([]); var one = P([default]); var same = P([new(1, 0, -1), new(1, 0, -1), new(1, 0, -1)]);
        ok &= none.Path.Length == 0 && one.Path.Length == 0 && same.Path.Length == 0;
        check("odd: no path, one point, one point many times: an empty plan, no fuss", ok);
        var two = P([default, new(0, 0, -100)]);
        var tiny = P([default, new(0, 0, -1f)]);
        var doubled = P(Line(100f, _ => 0f).SelectMany(q => new[] { q, q, q }).ToArray());
        var broken = P(Line(100f, _ => 0f).Select((q, i) => i % 7 == 3 ? new Vector3(float.NaN, 0, 0) : q).ToArray(), a => a with { Speed = float.NaN, MaxLeft = float.NaN, Curvature = float.NaN });
        var hair = P([default, new(0, 0, -30), new(3, 0, -30), new(3, 0, 0), new(3, 0, 60)]);
        var back = P(Line(100f, _ => 0f).Select(q => -q).ToArray());
        var away = P(Line(100f, _ => 40f));
        var zig = P(Enumerable.Range(0, 60).Select(i => new Vector3(i % 2 * 1.5f, 0, -1.2f * i)).ToArray());
        check($"odd: two points, doubled points, holes, a hairpin without a bend, a path backwards, far away, zigzag: always finite ({two.Verdict} {doubled.Verdict} {broken.Verdict} {hair.Verdict} {back.Verdict} {away.Verdict} {zig.Verdict})",
            new[] { two, tiny, doubled, broken, hair, back, away, zig }.All(Sound));
        var pole60 = new Place().Pole(0.9f, 60).Field;
        var near = fit.Plan(Ask(Line(200f, _ => 0f), rig, pole60));
        var behind = fit.Plan(Ask(Line(200f, _ => 0f), rig, pole60) with { Path = Line(200f, _ => 0f, 1.5f, -300f) });
        check($"odd: a route line that starts 300 m behind the truck gives the same plan ({behind.Verdict}, {behind.OffsetAt(58f):F2} and {near.OffsetAt(58f):F2} m)",
            behind.Verdict == near.Verdict && behind.Path.Length > 0 && MathF.Abs(behind.OffsetAt(58f) - near.OffsetAt(58f)) < 0.03f);
        var wall15 = new Place().Wall(-30f, 15f, 30f, 15f).Field;
        var post15 = new Place().Pole(0.3f, 15f).Field;
        bool seen = true;
        string said = "";
        foreach (float start in new[] { 0f, 10f, 90f, 105f, 150f, 600f })
        {
            var route = Line(200f, _ => 0f, 1.5f, -start);
            var w = fit.Plan(Ask(Line(200f, _ => 0f), rig, wall15) with { Path = route });
            var q = fit.Plan(Ask(Line(200f, _ => 0f), rig, post15) with { Path = route });
            seen &= w.Verdict == TightVerdict.Blocked && w.StopAhead is > 10f and < 15f && q.Verdict != TightVerdict.Clear;
            said += $" {w.Verdict} {w.StopAhead:F1}/{q.Verdict}";
        }
        check($"odd: a wall or a post 15 m ahead is seen wherever the route line starts, up to 600 m behind ({said.Trim()})", seen);
        var overlap = Line(60f, _ => 0f).Concat(Line(130f, _ => 0f, 1.5f, 57f)).ToArray();   // two pieces of road, the second starts 1.5 m inside the first
        var spliced = fit.Plan(Ask(overlap, rig, pole60));
        check($"odd: where two pieces of route overlap the line does not end ({spliced.Verdict}, {spliced.Along[^1]:F0} m, {spliced.OffsetAt(58f):F2} m aside at the pole)",
            spliced.Verdict == near.Verdict && spliced.Along[^1] > 110f && MathF.Abs(spliced.OffsetAt(58f) - near.OffsetAt(58f)) < 0.05f);
        check($"odd: two points are planned like many ({two.OffsetAt(40f):F2} and {doubled.OffsetAt(40f):F2} m)", MathF.Abs(two.OffsetAt(40f) - doubled.OffsetAt(40f)) < 0.05f && two.Verdict == TightVerdict.Shifted);

        // The whole scene turned and far from the origin, where a float only knows millimetres.
        float a = 2.1f;
        Vector2 T(Vector2 p) => new Vector2(p.X * MathF.Cos(a) - p.Y * MathF.Sin(a), p.X * MathF.Sin(a) + p.Y * MathF.Cos(a)) + new Vector2(-61234.5f, 48000.25f);
        var turned = new Place { Turn = T }.Pole(0.9f, 60).Field;
        var line = Line(140f, _ => 0f);
        var p0 = fit.Plan(Ask(line, rig, new Place().Pole(0.9f, 60).Field));
        var p1 = fit.Plan(Ask(line.Select(q => { var t = T(Flat(q)); return new Vector3(t.X, 0, t.Y); }).ToArray(), rig, turned));
        float apart = Enumerable.Range(0, 110).Max(s => MathF.Abs(p0.OffsetAt(s) - p1.OffsetAt(s)));
        check($"odd: turned around and 60 km out it plans the same ({apart * 100f:F1} cm apart)", apart < 0.06f && p1.Verdict == p0.Verdict);
    }

    static void Time(Action<string, bool> check)
    {
        var rig = Semi();
        var rnd = new Random(5);
        // 60 000 columns in all, islands along the way: about what a big toll plaza has.
        var place = new Place();
        for (int k = -8; k <= 8; k++) place.Island(k * 7f + 2.4f, k * 7f + 4.4f, 55, 75);
        for (int i = 0; i < 55000; i++) place.Pole((float)(rnd.NextDouble() - 0.5) * 300f is var x && MathF.Abs(x) < 6f ? x + 12f : x, (float)rnd.NextDouble() * 300f - 100f);
        var field = place.Field;
        var fit = new TightFit();
        var times = new List<double>();
        TightPlan? last = null;
        long memory = 0;
        for (int i = 0; i < 60; i++)
        {
            var ask = Ask(Line(160f, _ => i % 20 * 0.05f), rig, field) with { Previous = i % 2 == 0 ? last : null };
            long m = GC.GetAllocatedBytesForCurrentThread();
            var w = Stopwatch.StartNew();
            last = fit.Plan(ask);
            w.Stop();
            if (i >= 20) { times.Add(w.Elapsed.TotalMilliseconds); memory = Math.Max(memory, GC.GetAllocatedBytesForCurrentThread() - m); }
        }
        times.Sort();
        check($"time: a plan of 120 m takes {times[times.Count / 2]:F1} ms (worst {times[^1]:F1}) and {memory / 1024} KB ({last!.Verdict})", times[times.Count / 2] < 15 && memory < 200_000);
    }
}
