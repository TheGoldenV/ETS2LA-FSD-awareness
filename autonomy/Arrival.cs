using System.Numerics;

namespace Autonomy;

/// <summary>What a place on the map is for.</summary>
public enum SpotKind { Delivery, UnloadBay, LoadBay, Fuel, GarageFuel, Service, Rest, WeighStation, Dealer, Recruitment, Garage, GarageBuy, Ferry, Train, Toll, Barrier }

/// <summary>
///  A place the game reacts to, from the map: where it is, the way it points, and how close counts.
///  Kept apart from Spot (which is only for drawing), as this one also says what it is and whose.
/// </summary>
/// <param name="Radius">Metres. Only tolls carry their own in the map; the rest is Arrival's careful guess.</param>
/// <param name="Level">Parking bays: 1 easy, 2 medium, 3 hard; 0 otherwise.</param>
public sealed record MapSpot(SpotKind Kind, Vector3 At, Vector3 Forward, float Radius, string Label, ulong Uid,
                             string Company = "", string City = "", int Level = 0, int TrailerLength = 0)
{
    public Vector2 Flat => new(At.X, At.Z);

    /// <summary>For the overlay.</summary>
    public Spot Draw(Vector2 from) => new(At, Forward, Radius, Label, Vector2.Distance(from, Flat));
}

/// <summary>
///  One rigid piece of the rig (truck first), as Rig.Read gives it: along its own forward axis, metres from its origin.
///  Angle is Unit.Heading * Tau.
/// </summary>
public readonly record struct RigPart(Vector2 Origin, float Angle, float Front, float Rear, float Hook, float Axle, float Width = 2.6f)
{
    public Vector2 Forward => new(-MathF.Sin(Angle), -MathF.Cos(Angle));
    public Vector2 Nose => Origin + Forward * Front;
    public Box Box => new(Origin + Forward * ((Front + Rear) / 2f), Forward, (Front - Rear) / 2f, Width / 2f);
}

/// <summary>A way to drive to a spot: the line for the front of the truck, and what it is worth.</summary>
public sealed class ApproachPlan
{
    /// <summary>Points half a metre apart, from the truck's nose on. It runs a little past StopAt when there is room.</summary>
    public required Vector3[] Line { get; init; }
    /// <summary>Metres along Line of each point, and the speed (m/s) meant there for a stop at StopAt.</summary>
    public required float[] Along { get; init; }
    public required float[] Speeds { get; init; }
    /// <summary>How sharply the truck turns at each point (1/m, right positive).</summary>
    public required float[] Bends { get; init; }
    /// <summary>The whole rig at every fourth point, for drawing and for checking.</summary>
    public required Box[][] Swept { get; init; }
    /// <summary>Where along the line the nose should stop the first time.</summary>
    public required float StopAt { get; init; }
    /// <summary>The least air beside any part of the rig on the way (m, 3 at most).</summary>
    public required float Tightest { get; init; }
    public float Length => Along.Length == 0 ? 0f : Along[^1];

    /// <summary>
    ///  How sharply to turn now (1/m, right positive) so the nose runs back onto the line: the nose of a truck moves where it
    ///  points plus the turn times its distance from the rear axle, so aim that at a point a little further on.
    /// </summary>
    public float Steer(RigPart truck, float look = 2.5f)
    {
        if (Line.Length < 2) return 0f;
        float at = MathF.Min(Locate(truck.Nose).Along + look, Length + look);
        int i = Array.FindIndex(Along, a => a >= at);
        Vector2 aim;
        if (i > 0)
        {
            float t = (at - Along[i - 1]) / MathF.Max(Along[i] - Along[i - 1], 1e-3f);
            aim = Flat(Vector3.Lerp(Line[i - 1], Line[i], t));
        }
        else aim = Flat(Line[^1]) + Vector2.Normalize(Flat(Line[^1]) - Flat(Line[^2])) * (at - Length);   // straight on past its end
        Vector2 d = aim - truck.Nose, f = truck.Forward, right = new(-f.Y, f.X);
        float angle = MathF.Atan2(Vector2.Dot(d, right), MathF.Max(Vector2.Dot(d, f), 0.1f));
        return Math.Clamp(MathF.Tan(Math.Clamp(angle, -1.2f, 1.2f)) / MathF.Max(truck.Front - truck.Axle, 1f), -0.16f, 0.16f);
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);

    /// <summary>Where the nose is on the line: metres along it, and metres off it.</summary>
    public (float Along, float Off) Locate(Vector2 nose)
    {
        float best = float.MaxValue, at = 0f;
        for (int i = 0; i + 1 < Line.Length; i++)
        {
            Vector2 a = new(Line[i].X, Line[i].Z), d = new Vector2(Line[i + 1].X, Line[i + 1].Z) - a;
            float len = d.Length();
            if (len < 1e-4f) continue;
            float t = Math.Clamp(Vector2.Dot(nose - a, d) / (len * len), 0f, 1f), off = Vector2.Distance(nose, a + d * t);
            if (off < best) { best = off; at = Along[i] + len * t; }
        }
        return (at, best);
    }
}

/// <summary>What the planner may do.</summary>
public sealed record ApproachRules
{
    /// <summary>Tightest turn, 1/m of the rear axle. The truck can do about 0.15; this leaves it something to correct with.</summary>
    public float Sharpest { get; init; } = 0.11f;
    /// <summary>Air to keep on every side, metres.</summary>
    public float Margin { get; init; } = 0.25f;
    /// <summary>No planning from further away than this.</summary>
    public float Farthest { get; init; } = 110f;
    /// <summary>The nose stops this far past the spot. On 22 Dec a garage was bought with the nose 0.8 m past its spot.</summary>
    public float Past { get; init; } = 1f;
    /// <summary>Fastest in a yard, m/s.</summary>
    public float Fastest { get; init; } = 4f;
}

/// <summary>
///  Finds a way to drive forwards from where the rig stands to a spot, round everything solid. Company yards have no lanes
///  in the game's files (1155 of 1210), so it searches the free space: short arcs of five strengths, with the trailers
///  following as they do, best first. Takes up to a few tenths of a second: use a background thread.
/// </summary>
public static class ApproachPlanner
{
    private const float Step = 1f;         // m between checks
    private const int StepsPerArc = 2;     // so arcs are 2 m
    private const int Angles = 72;
    private const int MostNodes = 40000;

    private sealed class Node
    {
        public Vector2 Axle;
        public float Yaw, Bend, Cost;       // Yaw: forward = (cos, sin) in (x, z)
        public Vector2[] Tows = Array.Empty<Vector2>();   // their axles
        public Node? Parent;
        public int Arcs;
    }

    // The rig's shape, worked out once.
    private sealed class Shape
    {
        public float Nose, Hook;                                   // from the truck's axle
        public float[] Length = Array.Empty<float>(), NextHook = Array.Empty<float>();   // per trailer: hitch to axle; and where the next one is hitched, from its axle
        public (float From, float To, float Half)[] Bodies = Array.Empty<(float, float, float)>();   // per part, from its axle
        public (float At, float Radius)[][] Discs = Array.Empty<(float, float)[]>();
    }

    /// <param name="rig">Truck first, then trailers.</param>
    /// <param name="y">Road height under the truck.</param>
    /// <param name="lines">Lanes nearby in world coordinates, where there are any: preferred, not required.</param>
    /// <param name="parked">Things that are not in the field, such as parked trailers.</param>
    /// <returns>The plan, or null and why not.</returns>
    public static (ApproachPlan? Plan, string Why) Plan(IReadOnlyList<RigPart> rig, float y, MapSpot spot, ObstacleField field,
        IReadOnlyList<Vector3[]>? lines = null, IReadOnlyList<Box>? parked = null, ApproachRules? rules = null)
    {
        rules ??= new();
        if (rig.Count == 0) return (null, "no truck");
        Vector2 nose = rig[0].Nose, goal = spot.Flat;
        float away = Vector2.Distance(nose, goal);
        if (away > rules.Farthest) return (null, "too far away");

        var shape = Measure(rig);
        var air = new Air(field, nose, goal, y, spot.At.Y, lines, parked);
        string why = "no way in forwards";
        // The discs are a little rough, so the way found is checked again with the real boxes; if it fails, once more with more air.
        foreach (float extra in new[] { 0f, 0.2f, 0.45f })
        {
            var end = Search(rig, shape, air, goal, rules, rules.Margin + extra, out bool blocked);
            if (end == null) { if (blocked) why = "the spot itself is blocked"; break; }
            if (Finish(rig, shape, end, field, air, goal, spot, y, rules, parked) is { } plan) return (plan, "");
        }
        return (null, why);
    }

    private static Shape Measure(IReadOnlyList<RigPart> rig)
    {
        var truck = rig[0];
        var s = new Shape { Nose = truck.Front - truck.Axle, Hook = truck.Hook - truck.Axle, Length = new float[rig.Count - 1], NextHook = new float[rig.Count - 1] };
        for (int i = 1; i < rig.Count; i++)
        {
            s.Length[i - 1] = MathF.Max(rig[i].Hook - rig[i].Axle, 1f);
            if (i + 1 >= rig.Count) continue;
            // The game does not say where a second trailer is hitched: take it from how they stand now.
            Vector2 hitch = rig[i + 1].Origin + rig[i + 1].Forward * rig[i + 1].Hook;
            s.NextHook[i - 1] = Vector2.Dot(hitch - rig[i].Origin, rig[i].Forward) - rig[i].Axle;
        }
        s.Bodies = rig.Select(p => (p.Rear - p.Axle, p.Front - p.Axle, p.Width / 2f)).ToArray();
        s.Discs = s.Bodies.Select(b =>
        {
            int n = Math.Max(1, (int)MathF.Ceiling((b.Item2 - b.Item1) / b.Item3));
            float each = (b.Item2 - b.Item1) / n, radius = MathF.Sqrt(b.Item3 * b.Item3 + each * each / 4f);
            return Enumerable.Range(0, n).Select(k => (b.Item1 + each * (k + 0.5f), radius)).ToArray();
        }).ToArray();
        return s;
    }

    private static Vector2 Dir(float yaw) => new(MathF.Cos(yaw), MathF.Sin(yaw));

    // Moves truck and trailers forward by ds along an arc.
    private static (Vector2 Axle, float Yaw) Advance(Shape s, Vector2 axle, float yaw, float bend, float ds, Vector2[] tows)
    {
        axle += Dir(yaw + bend * ds / 2f) * ds;
        yaw += bend * ds;
        Vector2 hitch = axle + Dir(yaw) * s.Hook;
        for (int i = 0; i < tows.Length; i++)
        {
            Vector2 d = hitch - tows[i];
            d = d.LengthSquared() < 1e-6f ? Dir(yaw) : Vector2.Normalize(d);
            tows[i] = hitch - d * s.Length[i];
            hitch = tows[i] + d * s.NextHook[i];
        }
        return (axle, yaw);
    }

    // Each part's axle and the way it points.
    private static IEnumerable<(Vector2 Axle, Vector2 Forward)> Parts(Shape s, Vector2 axle, float yaw, Vector2[] tows)
    {
        Vector2 f = Dir(yaw), hitch = axle + f * s.Hook;
        yield return (axle, f);
        for (int i = 0; i < tows.Length; i++)
        {
            Vector2 d = Vector2.Normalize(hitch - tows[i]);
            yield return (tows[i], d);
            hitch = tows[i] + d * s.NextHook[i];
        }
    }

    // The least air round the rig, metres (below 0: in something).
    private static float Room(Shape s, Air air, Vector2 axle, float yaw, Vector2[] tows)
    {
        float least = float.MaxValue;
        int i = 0;
        foreach (var (at, f) in Parts(s, axle, yaw, tows))
        {
            foreach (var (along, radius) in s.Discs[i]) least = MathF.Min(least, air.At(at + f * along) - radius);
            i++;
        }
        return least;
    }

    private static Node? Search(IReadOnlyList<RigPart> rig, Shape s, Air air, Vector2 goal, ApproachRules rules, float margin, out bool blocked)
    {
        blocked = air.At(goal) < rig[0].Width / 2f;
        if (blocked) return null;
        var toGo = air.DistancesTo(goal, rig[0].Width / 2f);
        Vector2 f0 = rig[0].Forward;
        var start = new Node
        {
            Axle = rig[0].Origin + f0 * rig[0].Axle, Yaw = MathF.Atan2(f0.Y, f0.X),
            Tows = rig.Skip(1).Select(p => p.Origin + p.Forward * p.Axle).ToArray(),
        };
        // Standing against a fence is allowed, driving further into it is not.
        float startRoom = Room(s, air, start.Axle, start.Yaw, start.Tows);

        var open = new PriorityQueue<Node, float>();
        var seen = new Dictionary<(int, int, int), float>();
        open.Enqueue(start, 0f);
        int visited = 0;
        float longest = toGo(rig[0].Nose) * 2f + 80f;   // a loop round the yard is fine, a tour of it is not
        while (open.TryDequeue(out var n, out _))
        {
            Vector2 nose = n.Axle + Dir(n.Yaw) * s.Nose;
            if (Vector2.Distance(nose, goal) < 0.8f) return n;
            if (++visited > MostNodes) return null;
            for (int k = -2; k <= 2; k++)
            {
                float bend = rules.Sharpest * k / 2f;
                if (MathF.Abs(bend - n.Bend) > rules.Sharpest * 1.01f) continue;   // the wheel needs time from one side to the other
                Vector2 axle = n.Axle;
                float yaw = n.Yaw, cost = n.Cost + 0.4f * MathF.Abs(bend - n.Bend) / rules.Sharpest;
                var tows = (Vector2[])n.Tows.Clone();
                bool ok = true, there = false;
                for (int i = 0; i < StepsPerArc && ok && !there; i++)
                {
                    (axle, yaw) = Advance(s, axle, yaw, bend, Step, tows);
                    float room = Room(s, air, axle, yaw, tows), need = n.Arcs * StepsPerArc + i < 12 ? MathF.Min(margin, startRoom - 0.05f) : margin;
                    ok = room >= need && !Folded(s, axle, yaw, tows);
                    Vector2 tip = axle + Dir(yaw) * s.Nose;
                    cost += Step * (1f + 0.15f * Math.Abs(k) + 0.5f * MathF.Max(0f, 1f - room) + (air.OnLane(tip) ? 0f : 0.5f));
                    there = Vector2.Distance(tip, goal) < 0.8f;
                }
                if (!ok) continue;
                Vector2 end = axle + Dir(yaw) * s.Nose;
                float left = toGo(end);
                if (left == float.MaxValue || cost + left > longest) continue;
                var key = ((int)MathF.Round(end.X), (int)MathF.Round(end.Y), (int)MathF.Round(yaw / MathF.Tau * Angles) % Angles);
                if (key.Item3 < 0) key.Item3 += Angles;
                if (seen.TryGetValue(key, out float was) && was <= cost) continue;
                seen[key] = cost;
                open.Enqueue(new Node { Axle = axle, Yaw = yaw, Bend = bend, Cost = cost, Tows = tows, Parent = n, Arcs = n.Arcs + 1 }, cost + left * 1.15f);
            }
        }
        return null;
    }

    // A trailer more than 75 degrees off its puller would hit the cab.
    private static bool Folded(Shape s, Vector2 axle, float yaw, Vector2[] tows)
    {
        Vector2? before = null;
        foreach (var (_, f) in Parts(s, axle, yaw, tows))
        {
            if (before is { } b && Vector2.Dot(b, f) < 0.26f) return true;
            before = f;
        }
        return false;
    }

    // Drives the arcs once more in small steps with the real boxes, on past the spot while there is room.
    private static ApproachPlan? Finish(IReadOnlyList<RigPart> rig, Shape s, Node end, ObstacleField field, Air air, Vector2 goal, MapSpot spot, float y, ApproachRules rules, IReadOnlyList<Box>? parked)
    {
        var bends = new List<float>();
        for (var n = end; n.Parent != null; n = n.Parent) bends.Add(n.Bend);
        bends.Reverse();
        var first = end;
        while (first.Parent != null) first = first.Parent;

        Vector2 axle = first.Axle;
        float yaw = first.Yaw, run = 0f, tightest = 3f;
        var tows = (Vector2[])first.Tows.Clone();
        var line = new List<Vector3>();
        var along = new List<float>();
        var turns = new List<float>();
        var swept = new List<Box[]>();
        Box[] Boxes() => Parts(s, axle, yaw, tows).Select((p, i) => new Box(p.Axle + p.Forward * ((s.Bodies[i].From + s.Bodies[i].To) / 2f), p.Forward, (s.Bodies[i].To - s.Bodies[i].From) / 2f, s.Bodies[i].Half)).ToArray();
        void Put(float bend)
        {
            Vector2 p = axle + Dir(yaw) * s.Nose;
            line.Add(new Vector3(p.X, air.Ground(p), p.Y));
            along.Add(run);
            turns.Add(bend);
        }
        bool Clear(Box[] boxes, float margin)
        {
            foreach (var b in boxes)
            {
                float ground = air.Ground(b.Centre);
                if (field.Hits(b, ground, margin) || parked != null && parked.Any(p => Overlap(b, p))) return false;
                var (l, r) = field.Room(b, ground);
                tightest = MathF.Min(tightest, MathF.Min(l, r));
            }
            return true;
        }

        const float ds = 0.5f;
        // Standing right beside something is fine; the first metres may be that close too, but no closer.
        float air0 = 0.1f;
        while (air0 > -0.2f && !Clear(Boxes(), air0)) air0 -= 0.1f;
        if (air0 <= -0.2f) return null;
        tightest = 3f;
        Put(bends.Count > 0 ? bends[0] : 0f);
        swept.Add(Boxes());
        float near = Vector2.Distance(axle + Dir(yaw) * s.Nose, goal), nearAt = 0f;
        int steps = 0;
        bool Go(float bend)
        {
            (axle, yaw) = Advance(s, axle, yaw, bend, ds, tows);
            run += ds;
            var boxes = Boxes();
            if (!Clear(boxes, run < 12f ? air0 : 0.1f)) return false;
            Put(bend);
            if (++steps % 4 == 0) swept.Add(boxes);
            float d = Vector2.Distance(axle + Dir(yaw) * s.Nose, goal);
            if (d < near) { near = d; nearAt = run; }
            return true;
        }
        foreach (float bend in bends)
            for (float done = 0f; done < Step * StepsPerArc - 0.01f; done += ds)
            {
                if (!Go(bend)) return null;
                if (near < 0.8f && run > nearAt + 0.4f) break;   // at the spot, inside the last arc
            }
        // Room to creep on if the game does not react at the first stop.
        float over = 0f;
        for (; over < 4.5f; over += ds)
            if (!Go(0f)) break;

        float last = along[^1], stop = MathF.Min(nearAt + rules.Past, last);
        var speeds = along.Select((a, i) => SpeedAt(a, stop, turns[i], rules)).ToArray();
        for (int i = speeds.Length - 2; i >= 0; i--)   // and slow down before a bend, not in it
            speeds[i] = MathF.Min(speeds[i], MathF.Sqrt(speeds[i + 1] * speeds[i + 1] + 2f * 0.6f * (along[i + 1] - along[i])));
        return new ApproachPlan { Line = line.ToArray(), Along = along.ToArray(), Bends = turns.ToArray(), Speeds = speeds, Swept = swept.ToArray(), StopAt = stop, Tightest = tightest };
    }

    /// <summary>The speed meant at a point: a soft stop at the end (0.6 m/s²), and no more than 1.2 m/s² sideways.</summary>
    public static float SpeedAt(float along, float stop, float bend, ApproachRules rules) =>
        along >= stop ? 0f : MathF.Min(MathF.Min(rules.Fastest, MathF.Sqrt(2f * 0.6f * (stop - along))), MathF.Sqrt(1.2f / MathF.Max(MathF.Abs(bend), 0.01f)));

    private static bool Overlap(Box a, Box b)
    {
        foreach (Vector2 axis in new[] { a.Forward, a.Right, b.Forward, b.Right })
        {
            float ra = a.HalfLength * MathF.Abs(Vector2.Dot(a.Forward, axis)) + a.HalfWidth * MathF.Abs(Vector2.Dot(a.Right, axis));
            float rb = b.HalfLength * MathF.Abs(Vector2.Dot(b.Forward, axis)) + b.HalfWidth * MathF.Abs(Vector2.Dot(b.Right, axis));
            if (MathF.Abs(Vector2.Dot(b.Centre - a.Centre, axis)) > ra + rb) return false;
        }
        return true;
    }

    // How far the nearest solid thing is from any point around, looked up instead of searched for.
    private sealed class Air
    {
        private const float Cell = 0.25f;
        private const float Far = 1e7f;      // cells squared: more than any real distance here, small enough to stay exact
        private readonly Vector2 corner;
        private readonly int size;
        private readonly float[] free;       // metres to the nearest solid cell
        private readonly bool[]? lane;
        private readonly Vector2 from, way;  // ground height: a slope from the truck to the spot
        private readonly float y0, y1, length;

        public Air(ObstacleField field, Vector2 nose, Vector2 goal, float yHere, float yThere, IReadOnlyList<Vector3[]>? lines, IReadOnlyList<Box>? parked)
        {
            from = nose; length = MathF.Max(Vector2.Distance(nose, goal), 0.1f); way = (goal - nose) / length; y0 = yHere; y1 = yThere;
            float half = length / 2f + 35f;
            Vector2 middle = (nose + goal) / 2f;
            corner = middle - new Vector2(half, half);
            size = (int)(2f * half / Cell) + 1;
            free = new float[size * size];
            Array.Fill(free, Far);
            foreach (var c in field.All)
            {
                var p = new Vector2(c.X, c.Z);
                if (Index(p) is int i && i >= 0 && ObstacleField.Blocks(c, Ground(p))) free[i] = 0f;
            }
            if (parked != null)
                foreach (var b in parked)
                    for (float u = -b.HalfLength; u <= b.HalfLength; u += Cell)
                        for (float v = -b.HalfWidth; v <= b.HalfWidth; v += Cell)
                            if (Index(b.Centre + b.Forward * u + b.Right * v) is int i && i >= 0) free[i] = 0f;
            Spread();
            if (lines is { Count: > 0 })
            {
                lane = new bool[free.Length];
                foreach (var l in lines)
                    for (int i = 0; i + 1 < l.Length; i++)
                    {
                        Vector2 a = new(l[i].X, l[i].Z), d = new Vector2(l[i + 1].X, l[i + 1].Z) - a;
                        int n = (int)(d.Length() / 0.5f) + 1;
                        for (int k = 0; k <= n; k++)
                            for (float u = -1f; u <= 1f; u += Cell)
                                for (float v = -1f; v <= 1f; v += Cell)
                                    if (Index(a + d * k / n + new Vector2(u, v)) is int j && j >= 0) lane[j] = true;
                    }
            }
        }

        public float Ground(Vector2 p) => y0 + (y1 - y0) * Math.Clamp(Vector2.Dot(p - from, way) / length, 0f, 1f);

        private int Index(Vector2 p)
        {
            int x = (int)MathF.Floor((p.X - corner.X) / Cell), z = (int)MathF.Floor((p.Y - corner.Y) / Cell);
            return x < 0 || z < 0 || x >= size || z >= size ? -1 : z * size + x;
        }

        /// <summary>Metres to the nearest solid thing; outside the area looked at counts as solid.</summary>
        public float At(Vector2 p) => Index(p) is int i && i >= 0 ? free[i] : 0f;

        /// <summary>True everywhere when no lanes are known, so it makes no difference then.</summary>
        public bool OnLane(Vector2 p) => lane == null || Index(p) is int i && i >= 0 && lane[i];

        // Exact distances: along every row, then along every column (the lower envelope of parabolas).
        private void Spread()
        {
            var f = new float[size];
            var d = new float[size];
            var v = new int[size];
            var z = new float[size + 1];
            void Pass(int start, int stride)
            {
                for (int q = 0; q < size; q++) f[q] = free[start + q * stride];
                int k = 0;
                v[0] = 0; z[0] = float.MinValue; z[1] = float.MaxValue;
                for (int q = 1; q < size; q++)
                {
                    float s = (f[q] + (float)q * q - f[v[k]] - (float)v[k] * v[k]) / (2f * q - 2f * v[k]);
                    while (s <= z[k])
                    {
                        k--;
                        s = (f[q] + (float)q * q - f[v[k]] - (float)v[k] * v[k]) / (2f * q - 2f * v[k]);
                    }
                    v[++k] = q; z[k] = s; z[k + 1] = float.MaxValue;
                }
                k = 0;
                for (int q = 0; q < size; q++)
                {
                    while (z[k + 1] < q) k++;
                    d[q] = (q - v[k]) * (float)(q - v[k]) + f[v[k]];
                }
                for (int q = 0; q < size; q++) free[start + q * stride] = d[q];
            }
            for (int r = 0; r < size; r++) Pass(r * size, 1);
            for (int c = 0; c < size; c++) Pass(c, size);
            for (int i = 0; i < free.Length; i++) free[i] = MathF.Sqrt(free[i]) * Cell;
        }

        /// <summary>How far it is to the goal round the obstacles for something this wide, so the search does not run into dead ends.</summary>
        public Func<Vector2, float> DistancesTo(Vector2 goal, float half)
        {
            const int coarse = 4;   // 1 m
            int n = size / coarse;
            var dist = new float[n * n];
            Array.Fill(dist, float.MaxValue);
            int Of(Vector2 p)
            {
                int x = (int)((p.X - corner.X) / (Cell * coarse)), z = (int)((p.Y - corner.Y) / (Cell * coarse));
                return x < 0 || z < 0 || x >= n || z >= n ? -1 : z * n + x;
            }
            bool Open(int i) => free[(i / n * coarse + coarse / 2) * size + i % n * coarse + coarse / 2] >= half - 0.4f;
            var queue = new PriorityQueue<int, float>();
            int g = Of(goal);
            if (g >= 0) { dist[g] = 0f; queue.Enqueue(g, 0f); }
            while (queue.TryDequeue(out int i, out float at))
            {
                if (at > dist[i]) continue;
                int x = i % n, z = i / n;
                for (int dx = -1; dx <= 1; dx++)
                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int nx = x + dx, nz = z + dz, j = nz * n + nx;
                        if (nx < 0 || nz < 0 || nx >= n || nz >= n || j == i || !Open(j)) continue;
                        float to = at + (dx != 0 && dz != 0 ? 1.414f : 1f);
                        if (to < dist[j]) { dist[j] = to; queue.Enqueue(j, to); }
                    }
            }
            return p =>
            {
                int i = Of(p);
                if (i < 0) return float.MaxValue;
                float d = dist[i];
                // A nose right beside a wall may be in a cell that counts as closed: use its neighbours.
                if (d == float.MaxValue)
                    foreach (int j in new[] { i - 1, i + 1, i - n, i + n })
                        if (j >= 0 && j < dist.Length && dist[j] < d) d = dist[j] + 1f;
                return d == float.MaxValue ? d : MathF.Max(d - 1f, 0f);
            };
        }
    }
}

/// <summary>What the arrival helper may press Enter for.</summary>
public sealed record ArrivalRules
{
    /// <summary>Fuel, repairs, a garage for sale, a ferry: never on its own unless you allow it.</summary>
    public bool AllowPaid { get; init; }
    /// <summary>Places that open some other menu, change the time, or skip the parking.</summary>
    public bool AllowMenus { get; init; }
    public int Tries { get; init; } = 3;
    /// <summary>Seconds between tries, and seconds without your hands or feet on anything before one.</summary>
    public float Retry { get; init; } = 3f;
    public float Quiet { get; init; } = 2f;
    /// <summary>Seconds it must have stood still.</summary>
    public float Still { get; init; } = 0.6f;
    /// <summary>
    ///  It must have seen the truck come from at least this far away, metres. Switched on in the yard, it cannot know whether the
    ///  game has asked already, and then Enter would skip the parking.
    /// </summary>
    public float Seen { get; init; } = 20f;
    /// <summary>How far to creep on before the next try, metres.</summary>
    public float Creep { get; init; } = 1f;

    public bool Allows(SpotKind kind) => kind switch
    {
        SpotKind.Delivery or SpotKind.Toll => true,
        SpotKind.Fuel or SpotKind.GarageFuel or SpotKind.Service or SpotKind.GarageBuy or SpotKind.Ferry or SpotKind.Train => AllowPaid,
        _ => AllowMenus,
    };
}

public enum ArrivalPhase
{
    Idle,
    /// <summary>It drives the line to the spot.</summary>
    Driving,
    /// <summary>You drive; it still presses Enter when you stand on the spot.</summary>
    Yours,
    /// <summary>Standing on the spot, about to press or waiting for an answer.</summary>
    Standing,
    /// <summary>Over: the game took it, or did not react, and the rest is yours.</summary>
    Done,
}

/// <param name="Speed">m/s.</param>
/// <param name="Paused">The game is paused or a menu is open: telemetry "paused", or its simulated time stands still.</param>
/// <param name="QuietFor">Seconds since you last touched wheel, pedals or keys.</param>
/// <param name="Leg">Anything that changes when the job does: from, to, loaded or not, delivered.</param>
/// <param name="Loaded">On a job with the cargo on board: only then does Enter on a company's mark mean "deliver".</param>
public readonly record struct ArrivalView(double Now, RigPart Truck, float Speed, bool Paused, double QuietFor, string Leg, bool Loaded);

/// <param name="Speed">The speed to hold (m/s, 0: stand). Null: none of its business.</param>
/// <param name="Bend">How sharply to steer (1/m, right positive). Null: do not steer.</param>
/// <param name="Press">Press Enter now, once.</param>
/// <param name="Replan">It is off its line: plan again from here.</param>
public readonly record struct ArrivalOut(ArrivalPhase Phase, float? Speed, float? Bend, bool Press, bool Replan, string Status);

/// <summary>
///  The last metres: drives the planned line, stops on the spot, presses Enter once it stands, and then lets go. The first
///  sign that the game answered ends it for this job, because the same key means "skip parking" in the yard right afterwards.
/// </summary>
public sealed class ArrivalHelper
{
    private readonly ArrivalRules rules;
    private readonly ApproachRules drive;
    private readonly HashSet<(ulong, string)> answered = new();
    private string leg = "", last = "";
    private ApproachPlan? plan;
    private bool started, over, came;
    private int tries;
    private double pressed = double.MinValue, stillSince = double.MaxValue;

    public ArrivalHelper(ArrivalRules? rules = null, ApproachRules? drive = null) { this.rules = rules ?? new(); this.drive = drive ?? new(); }

    public MapSpot? Target { get; private set; }
    public ApproachPlan? Plan => plan;

    /// <summary>Sets off for a spot. False when this one was already dealt with on this job.</summary>
    public bool Begin(MapSpot spot, string leg)
    {
        if (answered.Contains((spot.Uid, leg))) return false;
        if (Target?.Uid == spot.Uid && this.leg == leg) return true;
        Cancel();
        Target = spot;
        this.leg = leg;
        return true;
    }

    /// <summary>The way in, when the planner has one. Give it again to let it drive once more after you took over.</summary>
    public void Use(ApproachPlan? way) { plan = way; started = false; }

    public void Cancel()
    {
        Target = null; plan = null; started = over = came = false; tries = 0; last = "";
        pressed = double.MinValue; stillSince = double.MaxValue;
    }

    public ArrivalOut Step(in ArrivalView v)
    {
        if (Target is not { } spot) return new(ArrivalPhase.Idle, null, null, false, false, "");
        if (over) return new(ArrivalPhase.Done, null, null, false, false, last);
        if (v.Leg != leg) return End(spot, "");   // delivered, picked up or cancelled

        float gap = Gap(v.Truck, spot);
        bool inside = gap <= spot.Radius;
        came |= gap >= rules.Seen;
        if (v.Paused)
        {
            stillSince = double.MaxValue;
            // A menu on the spot is taken for the game's question, even if it was you who paused: pressing once too few is
            // harmless, once too many picks something in a menu or skips the parking.
            if (inside || v.Now - pressed < 5) return End(spot, Handover(spot.Kind));
            return new(Phase(), null, null, false, false, "Paused.");
        }

        bool still = MathF.Abs(v.Speed) < 0.1f;
        if (!still) stillSince = double.MaxValue;
        else if (stillSince == double.MaxValue) stillSince = v.Now;

        if (started && v.QuietFor < 0.3) { plan = null; started = false; }   // you took it
        float? speed = null, bend = null;
        bool atStop = true, replan = false;
        if (plan != null && (started || v.QuietFor >= 1.0))
        {
            started = true;
            var (along, off) = plan.Locate(v.Truck.Nose);
            float stop = MathF.Min(plan.StopAt + tries * rules.Creep, MathF.Max(plan.Length, plan.StopAt)), left = stop - along;
            bend = plan.Steer(v.Truck);
            atStop = left <= 0.3f;
            replan = off > 1.5f && !atStop;
            bool waiting = tries > 0 && v.Now - pressed < rules.Retry;   // give the game time to answer before creeping on
            speed = atStop || replan || waiting ? 0f : MathF.Min(MathF.Max(0.5f, MathF.Sqrt(2f * 0.6f * left)), Cap(along));
        }

        if (inside && still && (atStop || tries > 0))
        {
            if (!rules.Allows(spot.Kind)) return new(ArrivalPhase.Standing, speed, bend, false, false, Refusal(spot.Kind));
            if (spot.Kind == SpotKind.Delivery && !v.Loaded)
                return new(ArrivalPhase.Standing, speed, bend, false, false, "On the company's mark. No cargo to deliver, so Enter is yours to press.");
            if (!came) return new(ArrivalPhase.Standing, speed, bend, false, false, "On the spot. Press Enter yourself: I did not see you arrive.");
            bool rested = v.Now - stillSince >= rules.Still && v.Now - pressed >= rules.Retry && v.QuietFor >= rules.Quiet;
            if (tries >= rules.Tries)
            {
                if (v.Now - pressed < rules.Retry) return new(ArrivalPhase.Standing, speed, bend, false, false, "Waiting for the game.");
                return End(spot, "The game does not react here. Press Enter yourself, or move a little.");
            }
            if (rested && atStop)
            {
                tries++;
                pressed = v.Now;
                return new(ArrivalPhase.Standing, speed, bend, true, false, $"Pressing Enter ({tries} of {rules.Tries}).");
            }
            string wait = v.QuietFor < rules.Quiet ? "On the spot. Hands off and I press Enter." : tries > 0 ? "Waiting for the game." : "On the spot.";
            return new(ArrivalPhase.Standing, speed, bend, false, false, wait);
        }
        string name = Name(spot);
        float metres = Vector2.Distance(v.Truck.Nose, spot.Flat);
        string text = replan ? "Off the line: looking for a new way in."
            : started ? $"{name} in {metres:0} m."
            : plan != null ? $"{name} in {metres:0} m. Hands off and I drive there."
            : rules.Allows(spot.Kind) && (v.Loaded || spot.Kind != SpotKind.Delivery) ? $"{name} in {metres:0} m. Drive onto the mark and stop: I press Enter."
            : $"{name} in {metres:0} m.";
        return new(Phase(), speed, bend, false, replan, text);
    }

    private ArrivalPhase Phase() => started ? ArrivalPhase.Driving : ArrivalPhase.Yours;

    private ArrivalOut End(MapSpot spot, string text)
    {
        answered.Add((spot.Uid, leg));
        over = true; plan = null; started = false; last = text;
        return new(ArrivalPhase.Done, null, null, false, false, text);
    }

    // The slowest of the bends in the next metres.
    private float Cap(float along)
    {
        float cap = drive.Fastest;
        for (int i = 0; i < plan!.Along.Length; i++)
            if (plan.Along[i] >= along - 1f && plan.Along[i] <= along + 5f)
                cap = MathF.Min(cap, MathF.Sqrt(1.2f / MathF.Max(MathF.Abs(plan.Bends[i]), 0.01f)));
        return cap;
    }

    // Which point of the truck the game measures from is not known, so any between its origin and its nose will do. But a toll
    // did not answer with the nose 6.3 m from its point and a range of 7 m, only further on: there it must be the origin.
    private static float Gap(in RigPart truck, MapSpot target)
    {
        Vector2 spot = target.Flat, d = spot - truck.Origin;
        if (target.Kind == SpotKind.Toll) return d.Length();
        float along = Math.Clamp(Vector2.Dot(d, truck.Forward), MathF.Min(0f, truck.Front), MathF.Max(0f, truck.Front));
        return Vector2.Distance(spot, truck.Origin + truck.Forward * along);
    }

    private static string Name(MapSpot s) => s.Kind switch
    {
        SpotKind.Delivery => "Delivery point", SpotKind.UnloadBay => "Parking bay", SpotKind.LoadBay => "Pickup bay",
        SpotKind.Fuel or SpotKind.GarageFuel => "Fuel pump", SpotKind.Service => "Service", SpotKind.Rest => "Parking",
        SpotKind.WeighStation => "Weigh station", SpotKind.Dealer => "Truck dealer", SpotKind.Recruitment => "Recruitment agency",
        SpotKind.Garage => "Garage", SpotKind.GarageBuy => "Garage for sale", SpotKind.Ferry => "Ferry", SpotKind.Train => "Train", SpotKind.Barrier => "Barrier", _ => "Toll",
    };

    /// <summary>What to say once a menu opened on the spot.</summary>
    private static string Handover(SpotKind kind) => kind == SpotKind.Delivery
        ? "Choose in the game's menu: park it yourself, or let the game do it." : "The rest is yours.";

    private static string Refusal(SpotKind kind) => kind switch
    {
        SpotKind.Fuel or SpotKind.GarageFuel => "At the pump. Engine off and hold Enter to fill up: that is yours to do, it costs money.",
        SpotKind.Service or SpotKind.GarageBuy or SpotKind.Ferry or SpotKind.Train => "On the spot. Press Enter yourself: it costs money.",
        SpotKind.UnloadBay => "At the bay. Park it, or press Enter to skip the parking.",
        SpotKind.Rest => "Parked. Press Enter yourself to sleep.",
        _ => "On the spot. Press Enter yourself.",
    };
}

/// <summary>A place along the planned route.</summary>
/// <param name="Ahead">Kilometres of route until there, as the game counts them.</param>
/// <param name="Side">Metres right of the route (negative: left).</param>
/// <param name="Across">Well on the other direction's side: on a motorway you cannot get there.</param>
public readonly record struct RouteStop(MapSpot Spot, float Ahead, float Side, bool Across = false);

/// <param name="Fuel">Litres.</param>
/// <param name="Average">Litres per km.</param>
/// <param name="Range">The game's own guess, km; 0 when it has none.</param>
/// <param name="RouteLeft">km to the destination.</param>
/// <param name="RouteMinutes">Game minutes to the destination.</param>
/// <param name="RestIn">Game minutes until you must sleep; null when that is switched off.</param>
public readonly record struct TripView(float Fuel, float Average, float Range, float RouteLeft, float RouteMinutes, float? RestIn);

/// <param name="Fuel">Line for the window, "" when there is nothing to worry about.</param>
/// <param name="FuelAt">Where to fill up: the last station that is still safely in reach.</param>
/// <param name="Both">A stop with fuel and parking, when both are needed.</param>
/// <param name="Say">Something new worth a message; null most of the time.</param>
public sealed record TripOut(string Fuel, string Rest, RouteStop? FuelAt, RouteStop? RestAt, RouteStop? Both, string? Say);

/// <summary>Watches fuel and tiredness against what lies along the route. Quiet as long as the trip works out.</summary>
public sealed class TripAdvisor
{
    private enum Need { None, Soon, Near, Last, Nowhere }
    private Need saidFuel, saidRest;

    /// <param name="stops">Along the route, in any order; see SpotIndex.AlongRoute.</param>
    public TripOut Step(TripView v, IReadOnlyList<RouteStop> stops)
    {
        // Places across the road are left out: whether you can turn off to them is not known, and counting on one could leave you dry.
        var ahead = stops.Where(s => !s.Across && s.Ahead > 0.2f && s.Ahead <= v.RouteLeft).OrderBy(s => s.Ahead).ToList();
        var fuel = ahead.Where(s => s.Spot.Kind == SpotKind.Fuel).ToList();
        var rest = ahead.Where(s => s.Spot.Kind == SpotKind.Rest).ToList();

        // The more careful of the game's guess and litres over use: hills ahead make either of them wrong.
        float range = v.Average > 0.05f ? v.Fuel / v.Average : float.MaxValue;
        if (v.Range > 0f) range = MathF.Min(range, v.Range);
        float spare = MathF.Max(10f, range * 0.08f);
        bool fuelShort = v.RouteLeft > 0f && range < float.MaxValue && range - spare < v.RouteLeft;
        var inReach = fuel.Where(s => s.Ahead <= range - spare).ToList();
        var (needFuel, fuelText) = fuelShort ? Judge($"Fuel for {Km(range)}.", "station", "you run dry", inReach, s => Km(s.Ahead), s => s.Ahead, range < 250f, 80f, 10f, 15f) : (Need.None, "");

        float perKm = v.RouteLeft > 0.1f ? v.RouteMinutes / v.RouteLeft : 0f;
        bool restShort = v.RestIn is { } due && v.RouteLeft > 0f && due - 10f < v.RouteMinutes;
        float left = v.RestIn ?? 0f;
        var beds = rest.Where(s => s.Ahead * perKm <= left - 10f).ToList();
        string head = left > 0f ? $"Rest due in {Time(left)}." : "You should have slept already.";
        var (needRest, restText) = restShort ? Judge(head, "parking", "you must sleep", beds, s => Time(s.Ahead * perKm), s => s.Ahead * perKm, left < 180f, 60f, 8f, 15f) : (Need.None, "");
        if (needRest == Need.Nowhere && rest.Count > 0) restText = $"{head} The next parking on your route is only in {Time(rest[0].Ahead * perKm)}.";

        RouteStop? both = null;
        if (needFuel is not (Need.None or Need.Nowhere) && needRest is not (Need.None or Need.Nowhere))
        {
            var pairs = inReach.Where(f => beds.Any(b => MathF.Abs(b.Ahead - f.Ahead) < 1f && b.Side * f.Side >= 0f)).ToList();
            if (pairs.Count > 0) both = pairs[^1];
        }

        // Say it when it gets more pressing, not every time; start over once it is solved.
        string? say = null;
        if (needRest > saidRest) say = restText;
        if (needFuel > saidFuel) say = say == null ? fuelText : fuelText + " " + say;
        if (say != null && both is { } b2) say += $" One stop does both: {Km(b2.Ahead)} from here.";
        saidFuel = needFuel == Need.None ? Need.None : Worst(saidFuel, needFuel);
        saidRest = needRest == Need.None ? Need.None : Worst(saidRest, needRest);
        return new(fuelText, restText, needFuel != Need.None && inReach.Count > 0 ? inReach[^1] : null, needRest != Need.None && beds.Count > 0 ? beds[^1] : null, both, say);
    }

    private static Need Worst(Need a, Need b) => a > b ? a : b;

    private static (Need, string) Judge(string head, string what, string end, List<RouteStop> reach, Func<RouteStop, string> far, Func<RouteStop, float> amount,
                                        bool low, float lastSoon, float near, float lastNear)
    {
        if (reach.Count == 0) return (Need.Nowhere, $"{head} No {what} on your side of the route before that: look for one now.");
        float next = amount(reach[0]), last = amount(reach[^1]);
        if (reach.Count == 1)
        {
            if (!low && last > lastSoon) return (Need.None, "");
            return (last < lastNear ? Need.Last : Need.Soon, $"{head} The only {what} on your route before {end} is in {far(reach[0])}.");
        }
        if (!low && last > lastSoon) return (Need.None, "");
        return (last < lastNear ? Need.Last : next < near ? Need.Near : Need.Soon, $"{head} Next {what} on your route in {far(reach[0])}, last one before {end} in {far(reach[^1])}.");
    }

    private static string Km(float km) => km < 10f ? $"{km.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture)} km" : $"{km:0} km";

    private static string Time(float minutes)
    {
        int m = Math.Max(0, (int)MathF.Round(minutes));
        return m < 60 ? $"{m} min" : m % 60 == 0 ? $"{m / 60} h" : $"{m / 60} h {m % 60} min";
    }
}
