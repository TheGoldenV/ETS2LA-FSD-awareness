using System.Numerics;

namespace Autonomy;

/// <summary>What the tight fit planner found.</summary>
public enum TightVerdict
{
    /// <summary>The line has the wished margin as it is: nothing changed. With an empty Path it means nothing: there was no line to judge.</summary>
    Clear,
    /// <summary>Moved aside, and now it has the wished margin.</summary>
    Shifted,
    /// <summary>It fits, but with less than the wished margin: slowly.</summary>
    Tight,
    /// <summary>No way found that does not touch something: stop.</summary>
    Blocked,
}

/// <summary>What the planner needs to know. Only Path, Rig and Poses are a must.</summary>
public sealed record TightInput
{
    /// <summary>The route line for the truck's steering reference point. May start behind the truck.</summary>
    public required IReadOnlyList<Vector3> Path { get; init; }
    public required RigModel Rig { get; init; }
    /// <summary>Where every part of the rig is now, truck first (RigModel.Poses).</summary>
    public required IReadOnlyList<RigPose> Poses { get; init; }
    public ObstacleField Field { get; init; } = ObstacleField.Empty;
    /// <summary>Parked or standing vehicles, solid like the rest.</summary>
    public IReadOnlyList<Box> Extra { get; init; } = Array.Empty<Box>();
    /// <summary>m/s.</summary>
    public float Speed { get; init; }
    /// <summary>How the truck turns now, 1/m, right positive. Not known: taken from the line if that is plausible.</summary>
    public float? Curvature { get; init; }
    /// <summary>How far the line may be moved to either side of the given path (metres, both positive).</summary>
    public float MaxLeft { get; init; } = 3f;
    public float MaxRight { get; init; } = 3f;
    /// <summary>The same per place: metres ahead along the path to (left, right). Takes the place of the two above.</summary>
    public Func<float, (float Left, float Right)>? Limits { get; init; }
    /// <summary>Metres of air wished for on both sides.</summary>
    public float Margin { get; init; } = 0.35f;
    public float LookAhead { get; init; } = 120f;
    /// <summary>Height of the rig: what hangs higher is no obstacle.</summary>
    public float Top { get; init; } = ObstacleField.High;
    /// <summary>The plan of the last tick: kept to unless there is a clearly better one.</summary>
    public TightPlan? Previous { get; init; }
}

/// <summary>A way through. The arrays run along Path, one value per point.</summary>
public sealed record TightPlan
{
    public TightVerdict Verdict { get; init; }
    /// <summary>The line for the steering reference point, from the truck on. With Clear: the given points, untouched.</summary>
    public Vector3[] Path { get; init; } = Array.Empty<Vector3>();
    /// <summary>Metres ahead along the given path, and how far the line was moved off it there (right positive).</summary>
    public float[] Along { get; init; } = Array.Empty<float>();
    public float[] Offset { get; init; } = Array.Empty<float>();
    /// <summary>Highest speed (m/s) with the front at this point. NoCap: as fast as you like. 0 from where it has to stand.</summary>
    public float[] Speeds { get; init; } = Array.Empty<float>();
    /// <summary>The least air (m) anywhere along the rig while its front is at this point. At most Reach.</summary>
    public float[] Air { get; init; } = Array.Empty<float>();
    /// <summary>Everything the rig sweeps over at this point, from its first part to its last.</summary>
    public (Vector3 Left, Vector3 Right)[] Swept { get; init; } = Array.Empty<(Vector3, Vector3)>();
    /// <summary>The tightest spot, null with plenty of room. Ahead is below 0 for a spot beside the rig already.</summary>
    public Pinch? Pinch { get; init; }
    /// <summary>The rig as it stands when it is tightest there.</summary>
    public Box[] Ghost { get; init; } = Array.Empty<Box>();
    public float GhostY { get; init; }
    /// <summary>Blocked: how many metres the front can still go before it must stand. Else null.</summary>
    public float? StopAhead { get; init; }
    /// <summary>Some part of the rig was already against something at the start.</summary>
    public bool Touching { get; init; }
    /// <summary>How much of a bend the route makes around each point, for the next plan.</summary>
    internal float[] Turned { get; init; } = Array.Empty<float>();
    /// <summary>How firmly each point was held to the route.</summary>
    internal float[] Pull { get; init; } = Array.Empty<float>();

    public const float NoCap = 100f, Reach = 3f;

    /// <summary>The line's offset (right positive) this many metres ahead along the given path.</summary>
    public float OffsetAt(float ahead)
    {
        if (Along.Length == 0) return 0f;
        int i = Array.BinarySearch(Along, ahead);
        if (i >= 0) return Offset[i];
        i = ~i;
        if (i == 0) return Offset[0];
        if (i == Along.Length) return Offset[^1];
        float t = (ahead - Along[i - 1]) / MathF.Max(Along[i] - Along[i - 1], 1e-4f);
        return Offset[i - 1] + (Offset[i] - Offset[i - 1]) * t;
    }

    /// <summary>
    ///  How sharply to turn now (1/m at the rear axle, right positive) so that the steering reference point runs along Path. The
    ///  front of a truck moves the way the cab points, plus the turn times its distance from the axle. So it is sent the way the
    ///  line goes where it will be once the wheels have followed, turned back towards the line by how far it is off, and less what
    ///  the cab itself will have turned by then. In a steady bend that leaves next to no error; aiming at a point further on would
    ///  cut the inside of it by most of the margin.
    ///  Costs next to nothing: call it as often as you steer, with the last plan.
    /// </summary>
    /// <param name="truck">Where the truck is now (RigModel.Poses, the first).</param>
    /// <param name="lag">Seconds until the wheels have done what they were told.</param>
    public float Steer(RigModel rig, in RigPose truck, float speed, float lag = 0.3f)
    {
        if (Path.Length < 2) return 0f;
        float front = rig.Units[0].Pull, best = float.MaxValue, off = 0f, run = 0f, at = 0f;
        Vector2 nose = truck.At(front);
        for (int i = 0; i + 1 < Path.Length; i++)
        {
            Vector2 a = Flat(Path[i]), leg = Flat(Path[i + 1]) - a;
            float length = leg.Length();
            if (!(length > 1e-3f)) continue;
            leg /= length;
            // Near, pointing our way, and rather early than late. Straight on past both ends.
            float t = Vector2.Dot(nose - a, leg);
            if (i > 0) t = MathF.Max(t, 0f);
            if (i + 2 < Path.Length) t = MathF.Min(t, length);
            Vector2 d = nose - a - leg * t;
            float score = d.Length() + 6f * (1f - Vector2.Dot(leg, truck.Forward)) + 0.02f * run;
            if (score < best) (best, off, at) = (score, Vector2.Dot(d, new Vector2(-leg.Y, leg.X)), run + t);
            run += length;
        }
        if (best == float.MaxValue) return 0f;
        speed = float.IsFinite(speed) ? MathF.Abs(speed) : 0f;
        float ahead = at + speed * lag;
        Vector2 way = On(ahead + 0.75f) - On(ahead - 0.75f), f = truck.Forward;
        float angle = Math.Clamp(MathF.Atan2(f.X * way.Y - f.Y * way.X, Vector2.Dot(f, way)) - MathF.Atan(off / MathF.Max(2.5f, speed)), -1.2f, 1.2f);
        // The wheels' part of that angle, x, turns the cab by k tan x meanwhile: x + k tan x = angle.
        float k = speed * lag / front, x = angle / (1f + k);
        for (int i = 0; i < 4; i++) { float tan = MathF.Tan(x); x -= (x + k * tan - angle) / (1f + k * (1f + tan * tan)); }
        return Math.Clamp(MathF.Tan(x) / front, -0.16f, 0.16f);
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);

    /// <summary>The line this many metres from its first point, straight on past both ends.</summary>
    private Vector2 On(float s)
    {
        Vector2 a = Flat(Path[0]), way = default;
        for (int i = 0; i + 1 < Path.Length; i++)
        {
            Vector2 p = Flat(Path[i]), leg = Flat(Path[i + 1]) - p;
            float length = leg.Length();
            if (!(length > 1e-3f)) continue;
            (a, way) = (p, leg / length);
            if (s <= length) return a + way * s;
            s -= length;
            a += leg;
        }
        return a + way * s;
    }
}

/// <summary>
///  Takes the whole rig past poles, booths and walls when the route line itself is wrong or too tight. It drives the rig along the
///  line in thought. With the wished air all the way it leaves the line alone. Else it first looks on which side of everything
///  to pass (a coarse search over all offsets), then bends the line smoothly until every part of the rig has its air, driving the
///  rig along it again after each change. So a wide swing before a corner is not a rule in here: it is what comes out when
///  the trailer would touch the inside of it.
///  Keeps its work space between calls: one instance, one thread at a time.
/// </summary>
public sealed class TightFit
{
    public const float Sharpest = 1f / 8f;   // 1/m, about what a truck's front can follow
    public const float Lateral = 1.6f;       // m/s² sideways, for a truck with a load
    public const float Braking = 1.2f;       // m/s², comfortable
    public const float NoFit = 0.05f;        // columns are 10 cm wide and known by their middle
    private const float Comfort = 1f;        // from here on more air is no better
    private const float Ds = 0.5f;           // m between line points; obstacles are sorted into bins half as long
    private const float KnotStep = 3f;       // the offset is a smooth curve with a knot this often
    private const int Phases = 6;            // line points per knot
    private const float HalfWide = 11f, CellWide = 0.1f;
    private const int Wide = (int)(2f * HalfWide / CellWide);
    private const int StationPoints = 4;     // line points per station of the coarse search
    private const float SideStep = 0.2f, SideMost = 6f;
    private const int Sides = 2 * (int)(SideMost / SideStep + 0.5f) + 1;
    private const float MarginWeight = 150f, ComfortWeight = 0.8f;

    // The line everything is measured from: the rig's own length behind the truck, then the route, joined smoothly.
    private int count, zero;                 // points, and the one where the truck's reference point is
    private Vector2[] at = new Vector2[512], way = new Vector2[512];
    private float[] bend = new float[512], high = new float[512], join = new float[512], left = new float[512], right = new float[512],
                    held = new float[512], pull = new float[512], shape = new float[512], sharp = new float[512], fastest = new float[512], keep = new float[512], turned = new float[512], pulled = new float[512];
    private Vector2 origin;

    // What is solid, by bin along the line and 10 cm across it.
    private int[] solid = Array.Empty<int>();
    private readonly List<Vector2> spots = new();
    private Vector2[] wallLeft = new Vector2[1024], wallRight = new Vector2[1024];
    private float[] middle = new float[1024];

    // The way being tried.
    private float[] offset = new float[512], turn = new float[512], air = new float[512];
    private Vector2[] line = new Vector2[512];
    private float[] sweptLeft = new float[512], sweptRight = new float[512];
    private int knots;
    private static readonly float[,] basis = MakeBasis();   // [phase, 4 knots × (value, slope, bend, jerk)]

    // The equations for the next change.
    private float[] normal = Array.Empty<float>(), slope = Array.Empty<float>(), change = Array.Empty<float>(), factor = Array.Empty<float>();
    private float[,] axleRow = new float[1, 1], hitchRow = new float[1, 1];

    private static readonly Vector2 none = new(float.NaN, float.NaN);

    private TightInput input = null!;
    private RigUnit[] units = Array.Empty<RigUnit>();
    private RigPose[] start = Array.Empty<RigPose>(), poses = Array.Empty<RigPose>();
    private Vector2 startOff;                                // the truck's place less the line's start: its steering error
    private float startSide, startSlope, startBend;          // the line's start off the route: metres, slope, bend
    private float[] touchLeft = Array.Empty<float>(), touchRight = Array.Empty<float>();
    private int[] tailAt = Array.Empty<int>(), noseAt = Array.Empty<int>(), tailStart = Array.Empty<int>(), noseStart = Array.Empty<int>();
    private float wish;

    private readonly record struct Result(float Cost, float Least, float LeftAir, float RightAir, int Unit, int Step, int Bin, bool LeftSide, int Stop);

    /// <summary>A way that was worked out: its knots (null: the route itself, with a plain join to it), on which side it passes things, and how it came out.</summary>
    private sealed record Way(float[]? Knots, float[] Middle, Result Result);

    /// <summary>Plans the way ahead. Never throws on odd paths: with nothing to follow (or only a line more than 6 m away) it gives an empty Clear plan.</summary>
    public TightPlan Plan(TightInput given)
    {
        input = given;
        var path = Clean(given.Path);
        if (path.Count < 2 || given.Poses.Count < given.Rig.Count) return new TightPlan();
        units = given.Rig.Units.ToArray();
        start = given.Poses.Take(units.Length).ToArray();
        foreach (var p in start)
            if (!Finite(p.Axle) || !Finite(p.Forward) || p.Forward.LengthSquared() < 0.25f) return new TightPlan();
        Fit(ref poses, units.Length); Fit(ref tailAt, units.Length); Fit(ref noseAt, units.Length); Fit(ref tailStart, units.Length); Fit(ref noseStart, units.Length);
        Fit(ref touchLeft, units.Length); Fit(ref touchRight, units.Length);
        float speed = float.IsFinite(given.Speed) ? MathF.Abs(given.Speed) : 0f, margin = Math.Clamp(given.Margin, 0f, 1f);

        if (!Lay(path, speed, out var raw, out float from, out bool onRoute)) return new TightPlan();
        Gather();
        FindMiddles();
        FindTouching();

        // As it is. After a shifted line, a little more air is asked for before it goes back to the route: no flickering.
        var previous = given.Previous;
        bool known = Recall(previous);
        wish = margin;
        AlongRoute();
        var plain = Try(null, false);
        var asIs = new Way(null, middle.AsSpan(0, count * 2).ToArray(), plain);
        if (onRoute && plain.Least >= margin + (previous is { Verdict: not TightVerdict.Clear } ? 0.1f : -0.01f)) return Report(asIs, path, raw, from, margin, true);

        wish = margin + 0.04f; // the bending stops a hair short of what it aims for
        FreeUp(speed);
        Sweep();
        var sweep = (Left: sweptLeft.AsSpan(0, count).ToArray(), Right: sweptRight.AsSpan(0, count).ToArray());

        Way? best = null;
        bool Good(Way? w) => w != null && w.Result.Least >= margin - 0.02f;
        // Another way is worth the work if it passes something on the other side, and has room where this one has some.
        bool Worth(Way? w) => Differs(w) && (w == null || shut == 0 || w.Result.Least < NoFit);
        // Is another way worth changing over to? Only when it is clearly better.
        bool Better(Way a, Way b, float by) => a.Result.Least > b.Result.Least + by || a.Result.Least > b.Result.Least - 0.02f && a.Result.Cost < b.Result.Cost * 0.7f;
        if (Search(sweep.Left, sweep.Right, known, default)) best = Bend(known);
        if (!Good(best) && known && Search(sweep.Left, sweep.Right, false, default) && Worth(best))
        {
            var other = Bend(false);
            if (best == null || Better(other, best, 0.12f)) best = other;
        }
        if (!Good(best) && best != null)
        {
            // The other way round whatever is in the way.
            var r = best.Result;
            Vector2 spot = r.LeftSide ? wallOf(best, r.Bin, true) : wallOf(best, r.Bin, false);
            if (Finite(spot) && r.Bin / 2 > zero + 2)
            {
                float y = Vector2.Dot(spot - at[r.Bin / 2], Side(way[r.Bin / 2]));
                if (Search(sweep.Left, sweep.Right, false, (r.Bin / 2, y, r.LeftSide ? -1 : 1)) && Worth(best))
                {
                    var other = Bend(false);
                    if (Better(other, best, known ? 0.12f : 0.03f)) best = other;
                }
            }
        }
        // No way through: then the route line up to the stop, unless bending it gets clearly further.
        if (best == null || best.Result.Least < NoFit && plain.Stop >= best.Result.Stop - 6) best = asIs;
        return Report(best, path, raw, from, margin, false);

        Vector2 wallOf(Way w, int bin, bool leftSide)
        {
            w.Middle.CopyTo(middle, 0);
            Walls();
            return leftSide ? wallLeft[bin] : wallRight[bin];
        }
    }

    private static bool Finite(Vector2 v) => float.IsFinite(v.X) && float.IsFinite(v.Y);
    private static Vector2 Side(Vector2 way) => new(-way.Y, way.X);
    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
    private static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;
    private static float Smooth(float t) { t = Math.Clamp(t, 0f, 1f); return t * t * (3f - 2f * t); }
    private static void Fit<T>(ref T[] a, int n) { if (a.Length < n) Array.Resize(ref a, Math.Max(n, a.Length * 3 / 2)); }

    private static float[,] MakeBasis()
    {
        var b = new float[Phases, 16];
        for (int p = 0; p < Phases; p++)
        {
            float t = (float)p / Phases, u = 1f - t, h = KnotStep;
            float[] v = { u * u * u / 6f, (3 * t * t * t - 6 * t * t + 4) / 6f, (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6f, t * t * t / 6f };
            float[] d = { -u * u / 2f, (3 * t * t - 4 * t) / 2f, (-3 * t * t + 2 * t + 1) / 2f, t * t / 2f };
            float[] c = { u, 3 * t - 2, 1 - 3 * t, t };
            float[] j = { -1, 3, -3, 1 };
            for (int k = 0; k < 4; k++) (b[p, k], b[p, 4 + k], b[p, 8 + k], b[p, 12 + k]) = (v[k], d[k] / h, c[k] / (h * h), j[k] / (h * h * h));
        }
        return b;
    }

    private static List<Vector3> Clean(IReadOnlyList<Vector3> path)
    {
        var clean = new List<Vector3>(path.Count);
        foreach (var p in path)
            if (float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z) && (clean.Count == 0 || Vector2.DistanceSquared(Flat(clean[^1]), Flat(p)) > 0.0025f)) clean.Add(p);
        // Two pieces of road that overlap give a line that steps back a little and then goes on: leave the step out.
        for (int i = 1; i + 1 < clean.Count; i++)
        {
            Vector2 here = Flat(clean[i]), way = Vector2.Normalize(here - Flat(clean[i - 1])), back = Flat(clean[i + 1]) - here;
            if (Vector2.Dot(back, way) > -0.5f * back.Length()) continue;
            float run = 0f;
            for (int j = i + 1; j < clean.Count && run < 12f; j++)
            {
                run += Vector2.Distance(Flat(clean[j]), Flat(clean[j - 1]));
                Vector2 d = Flat(clean[j]) - here;
                if (Vector2.Dot(d, way) <= 0.05f || MathF.Abs(Cross(way, d)) > 0.5f) continue;
                clean.RemoveRange(i + 1, j - i - 1);
                break;
            }
        }
        return clean;
    }

    // ------------------------------------------------------------------------------------------------ the line

    /// <summary>
    ///  Lays out the line: behind the truck a curve along the rig, ahead the route (rounded where its points make corners), with a
    ///  smooth join to it from where the truck is and the way it is going. A truck that follows the last plan starts on that instead,
    ///  or its own small errors would be planned in every tick, and never corrected.
    /// </summary>
    private bool Lay(List<Vector3> path, float speed, out Vector2[] raw, out float from, out bool onRoute)
    {
        raw = Array.Empty<Vector2>();
        onRoute = false;
        ref readonly var truck = ref units[0];
        Vector2 forward = Vector2.Normalize(start[0].Forward), front = start[0].Axle + forward * truck.Pull;
        origin = new Vector2(MathF.Round(front.X), MathF.Round(front.Y));

        // The place on the path: near, pointing our way, and rather early than late (it may come by here twice, so only the
        // hundred metres after it first comes near count; it may well start far behind).
        float run = 0f, best = float.MaxValue, off = 0f, near = float.MaxValue;
        from = 0f;
        for (int i = 0; i + 1 < path.Count; i++)
        {
            Vector2 a = Flat(path[i]), leg = Flat(path[i + 1]) - a;
            float length = leg.Length();
            leg /= length;
            float t = Vector2.Dot(front - a, leg);
            if (i > 0) t = MathF.Max(t, 0f);
            if (i + 2 < path.Count || t < 0f) t = MathF.Min(t, length);
            t = MathF.Min(t, length);
            float away = Vector2.Distance(front, a + leg * t), score = away + 6f * (1f - Vector2.Dot(leg, forward)) + 0.02f * run;
            if (near == float.MaxValue && away < SideMost && Vector2.Dot(leg, forward) > 0.5f) near = run;
            if (score < best && run < near + 100f) (best, from, off) = (score, run + t, away);
            run += length;
        }
        float reach = MathF.Min(Math.Clamp(input.LookAhead, 10f, 200f), run - from);
        if (reach < 2f || off > SideMost) return false;

        int ahead = (int)(reach / Ds), behind = (int)((input.Rig.Length + 4f) / Ds);
        zero = behind;
        count = behind + ahead + 1;
        Fit(ref at, count); Fit(ref way, count); Fit(ref line, count);
        Fit(ref bend, count); Fit(ref high, count); Fit(ref join, count); Fit(ref left, count); Fit(ref right, count); Fit(ref held, count);
        Fit(ref pull, count); Fit(ref shape, count); Fit(ref sharp, count); Fit(ref fastest, count); Fit(ref keep, count); Fit(ref turned, count); Fit(ref pulled, count);
        Fit(ref offset, count); Fit(ref turn, count); Fit(ref air, count); Fit(ref sweptLeft, count); Fit(ref sweptRight, count);
        Fit(ref wallLeft, count * 2); Fit(ref wallRight, count * 2); Fit(ref middle, count * 2);
        knots = ahead / Phases + 4;

        // The given path every half metre, some of it before and after for the rounding.
        const int pad = 9;
        raw = new Vector2[ahead + 1 + 2 * pad];
        var heights = new float[raw.Length];
        int n = 0;
        float done = 0f, piece = Vector2.Distance(Flat(path[0]), Flat(path[1]));
        for (int i = 0; i < raw.Length; i++)
        {
            float s = from + (i - pad) * Ds;
            while (n + 2 < path.Count && s > done + piece)
            {
                done += piece;
                n++;
                piece = Vector2.Distance(Flat(path[n]), Flat(path[n + 1]));
            }
            float t = (s - done) / piece;
            raw[i] = Flat(path[n]) - origin + (Flat(path[n + 1]) - Flat(path[n])) * t;
            heights[i] = path[n].Y + (path[n + 1].Y - path[n].Y) * Math.Clamp(t, 0f, 1f);
        }
        Span<float> weight = stackalloc float[2 * pad + 1];
        float sum = 0f;
        for (int k = -pad; k <= pad; k++) sum += weight[k + pad] = MathF.Exp(-(k * Ds) * (k * Ds) / (2f * 1.4f * 1.4f));
        for (int i = 0; i <= ahead; i++)
        {
            Vector2 p = default;
            float y = 0f;
            for (int k = 0; k <= 2 * pad; k++) { p += raw[i + k] * weight[k]; y += heights[i + k] * weight[k]; }
            at[zero + i] = p / sum;
            high[zero + i] = y / sum;
        }
        raw = raw[pad..^pad];
        // A line that turns back on the spot ends there: nothing with wheels can follow it.
        for (int i = 3; i + 3 <= ahead; i++)
        {
            Vector2 a = raw[i] - raw[i - 3], b = raw[i + 3] - raw[i];
            if (Vector2.Dot(a, b) > -0.5f * a.Length() * b.Length()) continue;
            ahead = i - 1;
            count = zero + ahead + 1;
            knots = ahead / Phases + 4;
            break;
        }
        if (ahead < 4) return false;
        Directions(zero, count);

        // Where to start: on the last plan if the truck is about there, else at the truck itself.
        Vector2 here = front - origin, heading = forward;
        float bent = float.NaN;
        const float most = 0.75f; // how far the front may move aside of the way the cab points, in the tightest turn
        if (input.Curvature is { } c && float.IsFinite(c))
        {
            float steer = Math.Clamp(MathF.Atan(truck.Pull * c), -most, most);
            heading = forward * MathF.Cos(steer) + Side(forward) * MathF.Sin(steer);
            bent = Math.Clamp(c, -1.5f * Sharpest, 1.5f * Sharpest);
        }
        Vector2 begin = here;
        bool given = !float.IsNaN(bent);
        if (input.Previous is { Path.Length: > 2 } last && OnLast(last, here, forward, out var lp, out var ld, out float lb)) (begin, heading, bent, given) = (lp, ld, lb, true);
        float side = Vector2.Dot(begin - at[zero], Side(way[zero])), angle = MathF.Atan2(Cross(way[zero], heading), Vector2.Dot(way[zero], heading));
        // The front moves the way it is steered, not the way the cab points: on a bend that is the line's way.
        if (!given && MathF.Abs(side) < 1f && MathF.Abs(angle) < most) angle = 0f;
        startOff = here - begin;
        angle = Math.Clamp(angle, -1f, 1f);
        float jump = given ? Math.Clamp(bent - bend[zero], -0.1f, 0.1f) : 0f;
        // Following it as well as a truck does: then it is on the route, and the errors are the steering's to mend.
        bool lastMoved = input.Previous is { Verdict: not TightVerdict.Clear };
        onRoute = MathF.Abs(side) < (lastMoved ? 0.05f : 0.4f) && MathF.Abs(angle) < (lastMoved ? 0.02f : 0.2f);
        if (onRoute && !lastMoved) { startOff = here - at[zero]; begin = at[zero]; heading = way[zero]; side = angle = jump = 0f; }
        float mostNow = Most(speed, 0f);
        float over = MathF.Max(MathF.Max(8f, speed * 2f), MathF.Max(MathF.Sqrt(9f * MathF.Abs(side) / mostNow), 5f * MathF.Abs(angle) / mostNow));
        over = MathF.Min(over, 90f);
        float e1 = MathF.Tan(angle) * Math.Clamp(1f - bend[zero] * side, 0.3f, 2f);
        (startSide, startSlope, startBend) = (side, e1, jump);
        for (int i = zero; i < count; i++)
        {
            // From (side, slope, bend) to nothing at all, with no jump in any of the three.
            float t = (i - zero) * Ds / over;
            float u = 1f - t, u3 = u * u * u;
            join[i] = t >= 1f ? 0f : u3 * (side * (1f + 3f * t + 6f * t * t) + e1 * over * t * (1f + 3f * t) + 0.5f * jump * over * over * t * t);
        }

        // Behind: a smooth curve from the last tail to the front. The rig need not be on it, it only gives every place its number.
        Vector2 first = Vector2.Normalize(heading), tailWay = start[^1].Forward;
        Vector2 tail = start[^1].At(units[^1].Rear - 1f) - origin, tip = begin;
        float chord = Vector2.Distance(tail, tip);
        for (int i = 0; i < zero; i++)
        {
            float t = (float)i / zero, t2 = t * t, t3 = t2 * t;
            at[i] = tail * (2 * t3 - 3 * t2 + 1) + tailWay * chord * (t3 - 2 * t2 + t) + tip * (-2 * t3 + 3 * t2) + first * chord * (t3 - t2);
            high[i] = high[zero];
            join[i] = 0f;
        }
        Directions(0, zero);

        // Limits, speeds and what counts where.
        for (int i = zero; i < count; i++)
        {
            float s = (i - zero) * Ds;
            var (l, r) = input.Limits?.Invoke(s) ?? (input.MaxLeft, input.MaxRight);
            l = float.IsFinite(l) ? Math.Clamp(l, 0f, SideMost) : 0f;
            r = float.IsFinite(r) ? Math.Clamp(r, 0f, SideMost) : 0f;
            // Already further out than allowed: at least not further still. And never across the middle of a bend.
            left[i] = MathF.Min(-l, side);
            right[i] = MathF.Max(r, side);
            if (bend[i] > 0.02f) right[i] = MathF.Min(right[i], MathF.Max(side, 0.6f / bend[i]));
            if (bend[i] < -0.02f) left[i] = MathF.Max(left[i], MathF.Min(side, 0.6f / bend[i]));
            fastest[i] = Slowest(speed, s);
            sharp[i] = MathF.Max(Most(speed, s), MathF.Abs(bend[i]));
        }
        return true;
    }

    /// <summary>The speed it can comfortably have come down to after s metres (not below walking pace).</summary>
    private static float Slowest(float speed, float s) => MathF.Sqrt(MathF.Max(speed * speed - 2f * Braking * s, 9f));
    private static float Most(float speed, float s) { float v = Slowest(speed, s); return MathF.Min(Sharpest, Lateral / (v * v)); }

    private void Directions(int a, int b)
    {
        for (int i = a; i < b; i++)
        {
            Vector2 d = at[Math.Min(i + 1, b - 1)] - at[Math.Max(i - 1, a)];
            way[i] = d.LengthSquared() > 1e-8f ? Vector2.Normalize(d) : i > a ? way[i - 1] : Vector2.Normalize(start[0].Forward);
        }
        for (int i = a; i < b; i++) bend[i] = i > a && i + 1 < b ? Curve(at[i - 1], at[i], at[i + 1]) : 0f;
        if (b - a > 2) { bend[a] = bend[a + 1]; bend[b - 1] = bend[b - 2]; }
    }

    /// <summary>Curvature through three points, right positive.</summary>
    private static float Curve(Vector2 a, Vector2 b, Vector2 c)
    {
        Vector2 p = b - a, q = c - b;
        float size = p.Length() * q.Length() * (p + q).Length();
        return size > 1e-6f ? 2f * Cross(p, q) / size : 0f;
    }

    private bool OnLast(TightPlan last, Vector2 here, Vector2 forward, out Vector2 p, out Vector2 d, out float bent)
    {
        (p, d, bent) = (default, default, 0f);
        var l = last.Path;
        if (last.Verdict == TightVerdict.Clear) return false;
        for (int i = 0; i + 1 < l.Length && i < 80; i++)
        {
            Vector2 a = Flat(l[i]) - origin, leg = Flat(l[i + 1]) - origin - a;
            float length = leg.Length();
            if (length < 1e-3f) continue;
            leg /= length;
            float t = Vector2.Dot(here - a, leg);
            if (t < (i == 0 ? -0.5f : 0f) || t > length) continue;
            // In a tight bend the front moves up to some 40 degrees aside of the way the cab points.
            if (MathF.Abs(Cross(leg, here - a)) > 0.5f || Vector2.Dot(leg, forward) < 0.73f) return false;
            // Its bend, over a few points: single ones are too coarse.
            int b0 = Math.Max(i - 2, 0), b2 = Math.Min(b0 + 6, l.Length - 1), b1 = (b0 + b2) / 2;
            bent = Curve(Flat(l[b0]) - origin, Flat(l[b1]) - origin, Flat(l[b2]) - origin);
            Vector2 before = i > 0 ? Flat(l[i]) - Flat(l[i - 1]) : leg, after = i + 2 < l.Length ? Flat(l[i + 2]) - Flat(l[i + 1]) : leg;
            before = before.LengthSquared() > 1e-6f ? Vector2.Normalize(before) : leg;
            after = after.LengthSquared() > 1e-6f ? Vector2.Normalize(after) : leg;
            float f = Math.Clamp(t / length, 0f, 1f);
            d = Vector2.Normalize(Vector2.Lerp(Vector2.Normalize(before + leg), Vector2.Normalize(leg + after), f));
            p = a + leg * t;
            return true;
        }
        return false;
    }

    // ------------------------------------------------------------------------------------------------ what is solid

    private void Gather()
    {
        int bins = count * 2;
        if (solid.Length < bins * Wide) solid = new int[bins * Wide * 5 / 4];
        Array.Clear(solid, 0, bins * Wide);
        spots.Clear();
        const int coarse = 4;
        Vector2 low = new(float.MaxValue), top = new(float.MinValue);
        for (int i = 0; i < count; i++) { low = Vector2.Min(low, at[i]); top = Vector2.Max(top, at[i]); }
        low += origin - new Vector2(HalfWide); top += origin + new Vector2(HalfWide);

        // The field is sorted by blocks of 4 m: whole blocks are skipped, or get their place on the line once.
        Span<int> guess = stackalloc int[6];
        int guesses = 0, bx = int.MinValue, bz = 0;
        var all = input.Field.All;
        for (int c = 0; c < all.Length; c++)
        {
            ref readonly var o = ref all[c];
            if (o.X < low.X || o.X > top.X || o.Z < low.Y || o.Z > top.Y) continue;
            int kx = (int)MathF.Floor(o.X / 4f), kz = (int)MathF.Floor(o.Z / 4f);
            if (kx != bx || kz != bz)
            {
                (bx, bz) = (kx, kz);
                guesses = Guess(new Vector2(kx * 4f + 2f, kz * 4f + 2f) - origin, coarse, guess);
            }
            for (int g = 0; g < guesses; g++) Place(new Vector2(o.X, o.Z) - origin, guess[g], o.Lo, o.Hi, false);
        }
        foreach (var box in input.Extra)
        {
            if (!Finite(box.Centre) || !Finite(box.Forward)) continue;
            Vector2 centre = box.Centre - origin;
            // Its outline, as dense as the field's columns, and once through the middle.
            int along = Math.Clamp((int)(box.HalfLength / 0.05f), 1, 600), across = Math.Clamp((int)(box.HalfWidth / 0.05f), 1, 100);
            for (int i = 0; i <= along; i++)
                for (int k = -1; k <= 1; k++) Put(centre + box.Forward * (box.HalfLength * (2f * i / along - 1f)) + box.Right * (k * box.HalfWidth));
            for (int i = 0; i <= across; i++)
                for (int k = -1; k <= 1; k += 2) Put(centre + box.Forward * (k * box.HalfLength) + box.Right * (box.HalfWidth * (2f * i / across - 1f)));
        }
        void Put(Vector2 p)
        {
            Span<int> near = stackalloc int[6];
            int n = Guess(p, coarse, near);
            for (int g = 0; g < n; g++) Place(p, near[g], 0f, 0f, true);
        }
    }

    /// <summary>The places where the line comes closest to a point: more than one if it doubles back.</summary>
    private int Guess(Vector2 p, int coarse, Span<int> into)
    {
        int n = 0;
        float before = float.MaxValue, now = Vector2.DistanceSquared(at[0], p);
        for (int i = 0; i < count && n < into.Length; i += coarse)
        {
            float next = i + coarse < count ? Vector2.DistanceSquared(at[i + coarse], p) : float.MaxValue;
            if (now <= before && now < next && now < (HalfWide + 4f) * (HalfWide + 4f)) into[n++] = i;
            before = now;
            now = next;
        }
        return n;
    }

    private void Place(Vector2 p, int i, float lo, float hi, bool whatever)
    {
        float along = 0f, y = 0f, stretch = 1f;
        for (int k = 0; k < 6; k++)
        {
            Vector2 d = p - at[i];
            along = Vector2.Dot(d, way[i]);
            y = Vector2.Dot(d, Side(way[i]));
            stretch = 1f - bend[i] * y;
            if (stretch < 0.15f) return;     // beyond the middle of the bend: another place sees it
            int step = (int)MathF.Round(along / (Ds * stretch));
            if (step == 0) break;
            int to = Math.Clamp(i + Math.Clamp(step, -8, 8), 0, count - 1);
            if (to == i) return;             // past either end
            i = to;
        }
        if (MathF.Abs(along) > 0.8f * Ds * MathF.Max(stretch, 1f) || MathF.Abs(y) >= HalfWide - CellWide) return;
        if (!whatever && !(hi > high[i] + ObstacleField.Low && lo < high[i] + input.Top)) return;
        int bin = Math.Clamp(2 * i + (along >= 0f ? 1 : 0), 0, 2 * count - 1), cell = (int)((y + HalfWide) / CellWide);
        ref int slot = ref solid[bin * Wide + cell];
        if (slot != 0) return;
        spots.Add(p);
        slot = spots.Count;
    }

    // Beside the rig as it stands, left and right of it is plain: which side of its own middle.
    private void FindMiddles()
    {
        Array.Clear(sweptLeft, 0, count);
        Array.Clear(sweptRight, 0, count);
        for (int u = 0; u < units.Length; u++)
        {
            var box = Local(u, start[u]);
            tailStart[u] = Nearest(start[u].At(units[u].Rear) - origin);
            noseStart[u] = Nearest(start[u].At(units[u].Front) - origin);
        }
        float last = 0f;
        for (int i = 0; i < count; i++)
        {
            float l = float.MaxValue, r = float.MinValue;
            if (i < zero)
                for (int u = 0; u < units.Length; u++)
                    if (i >= tailStart[u] - 1 && i <= noseStart[u] + 1 && Across(i, at[i], Side(way[i]), Local(u, start[u]), out float a, out float b)) { l = MathF.Min(l, a); r = MathF.Max(r, b); }
            if (l <= r) last = (l + r) / 2f;
            middle[2 * i] = middle[2 * i + 1] = i < zero ? last : join[i];
        }
        for (int i = Math.Max(zero - 4, 0); i < zero; i++) middle[2 * i] = middle[2 * i + 1] = middle[2 * i] * (zero - i) / 4f;
        behindMiddle = middle.AsSpan(0, 2 * zero).ToArray();
    }

    private float[] behindMiddle = Array.Empty<float>();

    private Box Local(int u, in RigPose pose)
    {
        ref readonly var unit = ref units[u];
        return new Box(pose.At((unit.Front + unit.Rear) / 2f) - origin, pose.Forward, (unit.Front - unit.Rear) / 2f, unit.HalfWidth);
    }

    private int Nearest(Vector2 p)
    {
        int best = 0;
        float d = float.MaxValue;
        for (int i = 0; i <= Math.Min(zero + 10, count - 1); i++)
            if (Vector2.DistanceSquared(at[i], p) is var e && e < d) (d, best) = (e, i);
        return best;
    }

    /// <summary>Where the line across the road at a point enters and leaves a box, in metres to the right of that point.</summary>
    private static bool Across(int i, Vector2 p, Vector2 side, in Box box, out float from, out float to)
    {
        (from, to) = (-HalfWide, HalfWide);
        Vector2 d = p - box.Centre;
        return Slab(Vector2.Dot(d, box.Forward), Vector2.Dot(side, box.Forward), box.HalfLength + 0.02f, ref from, ref to)
            && Slab(Vector2.Dot(d, box.Right), Vector2.Dot(side, box.Right), box.HalfWidth, ref from, ref to) && from < to;
    }

    private static bool Slab(float a, float b, float half, ref float from, ref float to)
    {
        if (MathF.Abs(b) < 1e-5f) return MathF.Abs(a) <= half;
        float t0 = (-half - a) / b, t1 = (half - a) / b;
        if (t0 > t1) (t0, t1) = (t1, t0);
        from = MathF.Max(from, t0); to = MathF.Min(to, t1);
        return from <= to;
    }

    private void AlongRoute()
    {
        behindMiddle.CopyTo(middle, 0);
        for (int i = zero; i < count; i++) middle[2 * i] = middle[2 * i + 1] = join[i];
        Walls();
    }

    /// <summary>The nearest solid spot left and right of the way chosen past each place.</summary>
    private void Walls()
    {
        for (int b = 0; b < 2 * count; b++)
        {
            int row = b * Wide, m = Math.Clamp((int)((middle[b] + HalfWide) / CellWide), 1, Wide - 2);
            wallLeft[b] = wallRight[b] = none;
            for (int c = m; c < Wide; c++)
                if (solid[row + c] is > 0 and var s && (c > m || Vector2.Dot(spots[s - 1] - at[b / 2], Side(way[b / 2])) >= middle[b])) { wallRight[b] = spots[s - 1]; break; }
            for (int c = m; c >= 0; c--)
                if (solid[row + c] is > 0 and var s && (c < m || Vector2.Dot(spots[s - 1] - at[b / 2], Side(way[b / 2])) < middle[b])) { wallLeft[b] = spots[s - 1]; break; }
        }
    }

    // Standing against something already: that much is forgiven, less and less over the first metres.
    // More than it is, for a tail swings out by up to a hand's width when its front leaves.
    private void FindTouching()
    {
        static float Forgiven(float room) => room < NoFit ? NoFit + 0.15f - room : 0f;
        for (int u = 0; u < units.Length; u++)
        {
            Array.Clear(touchLeft, u, 1);
            Array.Clear(touchRight, u, 1);
        }
        Walls();
        for (int u = 0; u < units.Length; u++)
        {
            var worst = Look(Local(u, start[u]), tailStart[u] - 1, noseStart[u] + 1);
            touchLeft[u] = Forgiven(MathF.Min(worst.Lf, worst.Lb));
            touchRight[u] = Forgiven(MathF.Min(worst.Rf, worst.Rb));
        }
    }

    // ------------------------------------------------------------------------------------------------ driving it in thought

    /// <summary>The least air on each side of a box, in its front half and its back half, and at which bin.</summary>
    private struct Worst
    {
        public float Lf, Lb, Rf, Rb;        // left front, left back, right front, right back
        public float LfAt, LbAt, RfAt, RbAt; // metres ahead of the box's middle
        public int LfBin, LbBin, RfBin, RbBin;
    }

    private Worst Look(in Box box, int from, int to)
    {
        var w = new Worst { Lf = TightPlan.Reach, Lb = TightPlan.Reach, Rf = TightPlan.Reach, Rb = TightPlan.Reach };
        int a = Math.Max(2 * from, 0), b = Math.Min(2 * to + 1, 2 * count - 1);
        Vector2 f = box.Forward, r = box.Right, c = box.Centre;
        float hl = box.HalfLength, hw = box.HalfWidth;
        for (int i = a; i <= b; i++)
        {
            Vector2 d = wallLeft[i] - c;
            float along = d.X * f.X + d.Y * f.Y;
            if (MathF.Abs(along) <= hl)
            {
                float room = -(d.X * r.X + d.Y * r.Y) - hw;
                if (along >= 0f) { if (room < w.Lf) (w.Lf, w.LfAt, w.LfBin) = (room, along, i); }
                else if (room < w.Lb) (w.Lb, w.LbAt, w.LbBin) = (room, along, i);
            }
            d = wallRight[i] - c;
            along = d.X * f.X + d.Y * f.Y;
            if (MathF.Abs(along) <= hl)
            {
                float room = d.X * r.X + d.Y * r.Y - hw;
                if (along >= 0f) { if (room < w.Rf) (w.Rf, w.RfAt, w.RfBin) = (room, along, i); }
                else if (room < w.Rb) (w.Rb, w.RbAt, w.RbBin) = (room, along, i);
            }
        }
        return w;
    }

    private void Follow(float[]? c)
    {
        for (int i = 0; i < count; i++)
        {
            float o = join[i];
            if (i >= zero && c != null)
            {
                o = 0f;
                int k = (i - zero) / Phases, p = (i - zero) % Phases;
                for (int q = 0; q < 4 && k + q < knots; q++) o += c[k + q] * basis[p, q];
            }
            offset[i] = o;
            line[i] = at[i] + Side(way[i]) * o;
        }
        for (int i = zero; i < count; i++) turn[i] = i > zero && i + 1 < count ? Curve(line[i - 1], line[i], line[i + 1]) : bend[i];
        if (count - zero > 2) { turn[zero] = turn[zero + 1]; turn[count - 1] = turn[count - 2]; }
    }

    /// <summary>
    ///  Drives the rig along the way given by these knots: what it costs, and where it is tightest. With <paramref name="solve"/>
    ///  also gathers how each knot changes that, for the next improvement.
    /// </summary>
    private Result Try(float[]? c, bool solve, int stride = 2)
    {
        Follow(c);
        int n = knots;
        if (solve)
        {
            Fit(ref normal, n * n); Fit(ref slope, n);
            Array.Clear(normal, 0, n * n); Array.Clear(slope, 0, n);
            if (axleRow.GetLength(0) < units.Length || axleRow.GetLength(1) < n) { axleRow = new float[units.Length, n + 8]; hitchRow = new float[units.Length, n + 8]; }
            Array.Clear(axleRow); Array.Clear(hitchRow);
        }
        float cost = Manner(solve);

        start.CopyTo(poses, 0);
        for (int u = 0; u < units.Length; u++) (tailAt[u], noseAt[u]) = (tailStart[u], noseStart[u]);
        float least = TightPlan.Reach, leftAir = TightPlan.Reach, rightAir = TightPlan.Reach;
        int unit = 0, stepAt = zero, bin = 2 * zero, stop = int.MaxValue;
        bool leftSide = false;
        Span<float> row = stackalloc float[n];
        float each = Ds * stride;
        Vector2 last = line[zero] + startOff;
        for (int i = zero; i < count; i += stride)
        {
            float s = (i - zero) * Ds;
            Vector2 to = line[i] + startOff * RigModel.Fade(s) + origin;
            float moved = i > zero ? Vector2.Distance(to - origin, last) : 0f;
            last = to - origin;
            if (i > zero) input.Rig.Step(poses, to);
            float here = TightPlan.Reach;
            for (int u = 0; u < units.Length; u++)
            {
                ref readonly var part = ref units[u];
                if (solve)
                {
                    // How far this part goes aside when a knot does: its axle comes round to where it is pulled.
                    float gain = 1f - MathF.Exp(-moved / part.Pull);
                    int upTo = Math.Min((i - zero) / Phases + 4, n);
                    if (u == 0)
                    {
                        int k = (i - zero) / Phases, p = (i - zero) % Phases;
                        for (int q = 0; q < n; q++) hitchRow[0, q] = 0f;
                        if (i > zero) for (int q = 0; q < 4 && k + q < n; q++) hitchRow[0, k + q] = basis[p, q];
                    }
                    else
                    {
                        float share = units[u - 1].Hitch / units[u - 1].Pull;
                        for (int q = 0; q < upTo; q++) hitchRow[u, q] = axleRow[u - 1, q] + share * (hitchRow[u - 1, q] - axleRow[u - 1, q]);
                    }
                    for (int q = 0; q < upTo; q++) axleRow[u, q] += gain * (hitchRow[u, q] - axleRow[u, q]);
                }
                var box = Local(u, poses[u]);
                Vector2 tail = box.Centre - box.Forward * box.HalfLength, nose = box.Centre + box.Forward * box.HalfLength;
                while (tailAt[u] + 1 < count && Vector2.Dot(tail - at[tailAt[u]], way[tailAt[u]]) > 0.5f * Ds) tailAt[u]++;
                while (noseAt[u] + 1 < count && Vector2.Dot(nose - at[noseAt[u]], way[noseAt[u]]) > 0.5f * Ds) noseAt[u]++;
                var w = Look(box, tailAt[u] - 2, noseAt[u] + 2);
                float forgive = 1f - Smooth((s - part.Pull) / (8f + 2f * part.Pull)), fl = touchLeft[u] * forgive, fr = touchRight[u] * forgive;
                cost += Count(w.Lf + fl, w.LfAt, 1f, u, solve, row) + Count(w.Lb + fl, w.LbAt, 1f, u, solve, row)
                      + Count(w.Rf + fr, w.RfAt, -1f, u, solve, row) + Count(w.Rb + fr, w.RbAt, -1f, u, solve, row);
                float l = MathF.Min(w.Lf, w.Lb) + fl, r = MathF.Min(w.Rf, w.Rb) + fr, m = MathF.Min(l, r);
                here = MathF.Min(here, m);
                if (m < least)
                {
                    (least, leftAir, rightAir, unit, stepAt, leftSide) = (m, l, r, u, i, l < r);
                    bin = l < r ? (w.Lf < w.Lb ? w.LfBin : w.LbBin) : (w.Rf < w.Rb ? w.RfBin : w.RbBin);
                }
            }
            for (int k = i; k < Math.Min(i + stride, count); k++) air[k] = here;
            if (here < NoFit && stop == int.MaxValue) stop = i;
        }
        return new Result(cost, least, leftAir, rightAir, unit, stepAt, bin, leftSide, stop);

        // Air short of the wish, on one side of one part. sign: which way moving right changes it.
        float Count(float room, float ahead, float sign, int u, bool also, Span<float> r)
        {
            if (room >= Comfort) return 0f;
            float a = Comfort - room, b = MathF.Max(wish - room, 0f), made = (ComfortWeight * a * a + MarginWeight * b * b) * each;
            if (!also) return made;
            ref readonly var part = ref units[u];
            float share = (ahead + (part.Front + part.Rear) / 2f) / part.Pull;
            int from = n, to = 0;
            for (int q = 0; q < n; q++)
            {
                r[q] = sign * (axleRow[u, q] + share * (hitchRow[u, q] - axleRow[u, q]));
                if (MathF.Abs(r[q]) > 0.002f) { from = Math.Min(from, q); to = q + 1; }
            }
            float weight = (ComfortWeight + (b > 0f ? MarginWeight : 0f)) * each, force = (ComfortWeight * a + MarginWeight * b) * each;
            for (int q = from; q < to; q++)
            {
                slope[q] -= force * r[q];
                float v = weight * r[q];
                for (int k = from; k <= q; k++) normal[q * n + k] += v * r[k];
            }
            return made;
        }
    }

    /// <summary>What the line itself costs: bends, changes of bend, being off the route, off the last plan, out of bounds.</summary>
    private float Manner(bool solve)
    {
        float cost = 0f;
        int n = knots;
        Span<float> value = stackalloc float[4], curve = stackalloc float[4], jerk = stackalloc float[4];
        for (int i = zero + 1; i + 1 < count; i++)
        {
            int k = (i - zero) / Phases, p = (i - zero) % Phases;
            float b2 = bend[i] * bend[i], easy = MathF.Min(0.04f, 0.5f * sharp[i]), stiff = 0.3f / (easy * easy) * Ds, over = 40f / (sharp[i] * sharp[i]) * Ds;
            for (int q = 0; q < 4; q++)
            {
                value[q] = basis[p, q];
                curve[q] = basis[p, 8 + q] + b2 * basis[p, q];
                jerk[q] = basis[p, 12 + q];
            }
            Add(turn[i] - shape[i], stiff, curve);
            float excess = MathF.Abs(turn[i]) - 0.96f * sharp[i];
            if (excess > 0f) Add(excess * MathF.Sign(turn[i]), over, curve);
            Add((turn[i + 1] - turn[i - 1]) / (2f * Ds), stiff * 6f, jerk);
            float off = offset[i];
            Add(off, pull[i] * Ds, value);
            if (keep[i] > 0f) Add(off - held[i], keep[i] * Ds, value);
            if (off < left[i] + 0.03f) Add(off - left[i] - 0.03f, 2000f * Ds, value);
            if (off > right[i] - 0.03f) Add(off - right[i] + 0.03f, 2000f * Ds, value);

            void Add(float miss, float weight, Span<float> by)
            {
                cost += weight * miss * miss;
                if (!solve) return;
                for (int q = 0; q < 4 && k + q < n; q++)
                {
                    slope[k + q] += weight * miss * by[q];
                    for (int m = 0; m <= q; m++) normal[(k + q) * n + k + m] += weight * by[q] * by[m];
                }
            }
        }
        return cost;
    }

    // ------------------------------------------------------------------------------------------------ finding the way

    /// <summary>
    ///  Where the line may move freely: around the places where the rig does not have its air. Elsewhere it is held to the route.
    ///  There, weaving to and fro within some 40 m is not worth following; longer swings and real bends keep their shape.
    /// </summary>
    private void FreeUp(float speed)
    {
        float before = Math.Clamp(14f + 2f * speed, 14f, 50f), tail = 0f;
        for (int i = zero; i < count; i++) pull[i] = 0f;
        for (int i = zero; i < count; i++)
        {
            if (air[i] >= wish + 0.1f) continue;
            int a = Math.Max(zero, i - (int)(before / Ds)), b = Math.Min(count - 1, i + (int)(6f / Ds));
            for (int k = a; k <= b; k++) pull[k] = 1f;
        }
        // Ramps of 10 m on both sides.
        const float ramp = Ds / 10f;
        for (int i = zero; i < count; i++) pull[i] = tail = MathF.Max(pull[i], tail - ramp);
        tail = 0f;
        for (int i = count - 1; i >= zero; i--) pull[i] = tail = MathF.Max(pull[i], tail - ramp);
        int w = (int)(15f / Ds);
        Span<float> blur = stackalloc float[w + 1];
        for (int k = 0; k <= w; k++) blur[k] = MathF.Exp(-(k * Ds) * (k * Ds) / (2f * 9f * 9f));
        for (int i = zero; i < count; i++)
        {
            float free = Smooth(pull[i]);
            // Firm on the route, free around the tight places. From one plan to the next only a little changes, or the line would
            // jump when the last trailer is out and the place no longer counts.
            pull[i] = 0.3f * MathF.Pow(0.1f, free);
            if (pulled[i] > 0f) pull[i] = pulled[i] * MathF.Pow(pull[i] / pulled[i], 0.1f);
            Vector2 a = way[Math.Max(i - w, zero)], b = way[Math.Min(i + w, count - 1)];
            // Halfway round a bend only what is left of it can be seen: the last plan still knows the whole of it.
            turned[i] = MathF.Max(turned[i], MathF.Abs(MathF.Atan2(Cross(a, b), Vector2.Dot(a, b))));
            float slow = 0f, all = 0f;
            for (int k = Math.Max(i - w, zero); k <= Math.Min(i + w, count - 1); k++) { float g = blur[Math.Abs(k - i)]; slow += g * bend[k]; all += g; }
            shape[i] = bend[i] + (slow / all - bend[i]) * free * (1f - Smooth((turned[i] - 0.4f) / 0.45f));
        }
    }

    /// <summary>The last plan's offsets on today's line. False if it is somewhere else altogether.</summary>
    private bool Recall(TightPlan? previous)
    {
        for (int i = zero; i < count; i++) keep[i] = held[i] = turned[i] = pulled[i] = 0f;
        if (previous == null || previous.Verdict == TightVerdict.Clear || previous.Path.Length < 3) return false;
        var l = previous.Path;
        int j = 0, known = 0;
        for (int i = zero; i < count; i++)
        {
            Vector2 p = at[i], d = way[i];
            while (j + 1 < l.Length && Vector2.Dot(Flat(l[j + 1]) - origin - p, d) < 0f) j++;
            if (j + 1 >= l.Length) break;
            Vector2 a = Flat(l[j]) - origin, b = Flat(l[j + 1]) - origin;
            float da = Vector2.Dot(a - p, d), db = Vector2.Dot(b - p, d);
            if (da > 0.01f || db - da < 1e-3f) continue;
            float y = Vector2.Dot(Vector2.Lerp(a, b, Math.Clamp(-da / (db - da), 0f, 1f)) - p, Side(d));
            if (MathF.Abs(y) > SideMost + 1f) continue;
            held[i] = y;
            turned[i] = previous.Turned[j];
            pulled[i] = previous.Pull[j];
            // Near the truck it is all but settled, far out it may still change.
            keep[i] = 0.6f - 0.5f * Smooth((i - zero) * Ds / 60f);
            known++;
        }
        return known > 8;
    }

    private void Sweep()
    {
        for (int i = 0; i < count; i++) (sweptLeft[i], sweptRight[i]) = (float.MaxValue, float.MinValue);
        start.CopyTo(poses, 0);
        for (int u = 0; u < units.Length; u++) (tailAt[u], noseAt[u]) = (tailStart[u], noseStart[u]);
        for (int i = zero; i < count; i++)
        {
            if (i > zero) input.Rig.Step(poses, line[i] + startOff * RigModel.Fade((i - zero) * Ds) + origin);
            for (int u = 0; u < units.Length; u++)
            {
                var box = Local(u, poses[u]);
                Vector2 tail = box.Centre - box.Forward * box.HalfLength, nose = box.Centre + box.Forward * box.HalfLength;
                while (tailAt[u] + 1 < count && Vector2.Dot(tail - at[tailAt[u]], way[tailAt[u]]) > 0.5f * Ds) tailAt[u]++;
                while (noseAt[u] + 1 < count && Vector2.Dot(nose - at[noseAt[u]], way[noseAt[u]]) > 0.5f * Ds) noseAt[u]++;
                for (int k = Math.Max(tailAt[u] - 1, 0); k <= Math.Min(noseAt[u] + 1, count - 1); k++)
                    if (Across(k, at[k], Side(way[k]), box, out float a, out float b))
                    {
                        sweptLeft[k] = MathF.Min(sweptLeft[k], a);
                        sweptRight[k] = MathF.Max(sweptRight[k], b);
                    }
            }
        }
        float half = units[0].HalfWidth, widest = units.Max(u => u.HalfWidth);
        for (int i = 0; i < count; i++)
        {
            if (sweptLeft[i] > sweptRight[i]) (sweptLeft[i], sweptRight[i]) = (offset[i] - half, offset[i] + half);
            // The last trailer never gets to the far end in this look: at least its width counts there.
            if (i > zero && count - i < (int)(input.Rig.Length / Ds)) (sweptLeft[i], sweptRight[i]) = (MathF.Min(sweptLeft[i], offset[i] - widest), MathF.Max(sweptRight[i], offset[i] + widest));
        }
    }

    private float[] sums = Array.Empty<float>();
    private int[] back = Array.Empty<int>();
    private bool[] closed = Array.Empty<bool>();
    private int shut;      // places where the way last found has no room at all, by the coarse look
    private readonly float[] toLeft = new float[Wide], toRight = new float[Wide];

    /// <summary>
    ///  On which side to pass everything: the cheapest way over all offsets at once, station by station, with the room the rig
    ///  sweeps on this line. Fills the middles. ban: at this point the way must be on this side of y (the other way round).
    /// </summary>
    private bool Search(float[] sweepLeft, float[] sweepRight, bool recall, (int At, float Y, int Side) ban)
    {
        int stations = (count - 1 - zero) / StationPoints + 1, begin = (int)MathF.Round(startSide / SideStep) + Sides / 2;
        if (stations < 2 || begin < 0 || begin >= Sides) return false;
        Fit(ref sums, stations * Sides); Fit(ref back, stations * Sides); Fit(ref closed, stations * Sides);
        const float step = StationPoints * Ds;
        for (int j = 0; j < stations; j++)
        {
            int i = zero + j * StationPoints;
            // How far it is to the next solid thing left and right, from every offset.
            int b0 = Math.Max(2 * i - StationPoints, 2 * zero), b1 = Math.Min(2 * i + StationPoints, 2 * count);
            float gap = 99f, eatLeft = 0f, eatRight = 0f;
            for (int k = Math.Max(i - 2, 0); k <= Math.Min(i + 2, count - 1); k++) (eatLeft, eatRight) = (MathF.Max(eatLeft, -sweepLeft[k] + join[k]), MathF.Max(eatRight, sweepRight[k] - join[k]));
            for (int c = 0; c < Wide; c++)
            {
                gap += CellWide;
                for (int b = b0; b < b1; b++) if (solid[b * Wide + c] != 0) { gap = 0f; break; }
                toLeft[c] = gap;
            }
            gap = 99f;
            for (int c = Wide - 1; c >= 0; c--) { gap = toLeft[c] == 0f ? 0f : gap + CellWide; toRight[c] = gap; }

            float slopeMost = MathF.Min(0.5f, 8f * sharp[i]), stiff = 0.4f / slopeMost;
            int far = Math.Max(1, (int)(slopeMost * step / SideStep));
            for (int y = 0; y < Sides; y++)
            {
                float off = (y - Sides / 2) * SideStep;
                int c = Math.Clamp((int)((off + HalfWide) / CellWide), 0, Wide - 1);
                float room = MathF.Min(toLeft[c] - eatLeft, toRight[c] - eatRight), cost = pull[i] * off * off * step;
                if (room < Comfort) cost += ComfortWeight * (Comfort - room) * (Comfort - room) * step;
                if (room < wish) cost += MarginWeight * (wish - room) * (wish - room) * step + (room < NoFit ? 60f : 0f);
                if (off < left[i] - 0.01f || off > right[i] + 0.01f) cost += 1e5f;
                if (ban.Side != 0 && Math.Abs(ban.At - i) <= StationPoints / 2 && (off - ban.Y) * ban.Side < 0f) cost += 1e5f;
                if (recall && keep[i] > 0f) { float d = MathF.Min(MathF.Abs(off - held[i]), 1f); cost += 3f * d * d * step; }

                float bestSum = float.MaxValue;
                int bestFrom = y;
                if (j == 0) bestSum = y == begin ? 0f : 1e7f;
                else
                    for (int f = Math.Max(0, y - far); f <= Math.Min(Sides - 1, y + far); f++)
                    {
                        float d = (y - f) * SideStep, sum = sums[(j - 1) * Sides + f] + stiff * d * d;
                        if (sum < bestSum) (bestSum, bestFrom) = (sum, f);
                    }
                sums[j * Sides + y] = bestSum + cost;
                closed[j * Sides + y] = room < NoFit;
                back[j * Sides + y] = bestFrom;
            }
        }
        int end = 0;
        for (int y = 1; y < Sides; y++) if (sums[(stations - 1) * Sides + y] < sums[(stations - 1) * Sides + end]) end = y;
        if (sums[(stations - 1) * Sides + end] >= 1e5f) return false;
        shut = 0;
        for (int j = stations - 1; j >= 0; j--)
        {
            int i = zero + j * StationPoints;
            if (closed[j * Sides + end]) shut++;
            float o = (end - Sides / 2) * SideStep;
            for (int k = i; k < Math.Min(i + StationPoints, count); k++)
            {
                float next = j + 1 < stations && i + StationPoints < count ? middle[2 * (i + StationPoints)] : o;
                float t = (float)(k - i) / StationPoints;
                middle[2 * k] = o + (next - o) * t;
                middle[2 * k + 1] = o + (next - o) * (t + 0.5f / StationPoints);
            }
            end = back[j * Sides + end];
        }
        behindMiddle.CopyTo(middle, 0);
        return true;
    }

    /// <summary>Does the way just found pass anything on the other side? Else it is the same way, and bending gives the same again.</summary>
    private bool Differs(Way? other)
    {
        if (other == null) return true;
        for (int b = 2 * zero; b < 2 * count; b++)
        {
            int from = (int)((MathF.Min(other.Middle[b], middle[b]) + HalfWide) / CellWide), to = (int)((MathF.Max(other.Middle[b], middle[b]) + HalfWide) / CellWide);
            for (int c = Math.Max(from, 0); c <= Math.Min(to, Wide - 1); c++) if (solid[b * Wide + c] != 0) return true;
        }
        return false;
    }

    /// <summary>
    ///  Bends the line, on the sides just chosen, until every part has its air: drive it, see which knots would help, move them,
    ///  drive again. A change that makes it worse is taken back and tried smaller.
    /// </summary>
    private Way Bend(bool recall)
    {
        Walls();
        if (!recall) Array.Clear(keep, zero, count - zero);
        int n = knots;
        Fit(ref change, n); Fit(ref factor, n * n);
        var c = Fit(recall);
        var next = new float[n];
        var now = Try(c, true);
        float careful = 1e-3f;
        for (int round = 0; round < 24; round++)
        {
            if (!Solve(careful)) { careful *= 10f; continue; }
            float most = 0f;
            for (int q = 0; q < n; q++)
            {
                next[q] = q < 3 ? c[q] : c[q] - Math.Clamp(change[q], -1.5f, 1.5f);
                most = MathF.Max(most, MathF.Abs(next[q] - c[q]));
            }
            if (most < 0.004f) break;
            var tried = Try(next, false);
            if (tried.Cost < now.Cost)
            {
                bool little = now.Cost - tried.Cost < 0.003f * now.Cost;
                (c, next) = (next, c);
                careful = MathF.Max(careful * 0.3f, 1e-4f);
                now = tried;
                if (little) break;
                now = Try(c, true);
            }
            else if ((careful *= 12f) > 1e4f) break;
        }
        // Once more in small steps: this is what counts.
        return new Way(c, middle.AsSpan(0, 2 * count).ToArray(), Try(c, false, 1));
    }

    /// <summary>The knots that come closest to the coarse way (or the last plan where there is one), smoothly.</summary>
    private float[] Fit(bool recall)
    {
        int n = knots;
        Fit(ref normal, n * n); Fit(ref slope, n);
        Array.Clear(normal, 0, n * n); Array.Clear(slope, 0, n);
        // The first three give the start its place, slope and bend; they stay as they are.
        var c = new float[n];
        const float h = KnotStep;
        c[1] = startSide - h * h * startBend / 6f;
        c[0] = c[1] + h * h * startBend / 2f - h * startSlope;
        c[2] = c[1] + h * h * startBend / 2f + h * startSlope;
        for (int i = zero + 1; i < count; i++)
        {
            int k = (i - zero) / Phases, p = (i - zero) % Phases;
            float want = recall && keep[i] > 0f ? held[i] : middle[2 * i], stiff = 60f, short0 = -want, bent = 0f;
            for (int q = 0; q < 4 && k + q < n; q++) { short0 += c[k + q] * basis[p, q]; bent += c[k + q] * basis[p, 8 + q]; }
            for (int q = 0; q < 4 && k + q < n; q++)
            {
                slope[k + q] += short0 * basis[p, q] + stiff * bent * basis[p, 8 + q];
                for (int m = 0; m <= q; m++) normal[(k + q) * n + k + m] += basis[p, q] * basis[p, m] + stiff * basis[p, 8 + q] * basis[p, 8 + m];
            }
        }
        if (Solve(1e-3f)) for (int q = 3; q < n; q++) c[q] = -change[q];
        return c;
    }

    // normal × change = slope, by Cholesky. The first three knots stay: the line leaves the truck without a jump.
    private bool Solve(float careful)
    {
        int n = knots;
        for (int i = 3; i < n; i++)
        {
            for (int j = 3; j <= i; j++)
            {
                float v = normal[i * n + j];
                if (i == j) v += careful * (1f + v) + 1e-5f;
                for (int k = 3; k < j; k++) v -= factor[i * n + k] * factor[j * n + k];
                if (i == j)
                {
                    if (!(v > 1e-9f)) return false;
                    factor[i * n + i] = MathF.Sqrt(v);
                }
                else factor[i * n + j] = v / factor[j * n + j];
            }
        }
        for (int i = 3; i < n; i++)
        {
            float v = slope[i];
            for (int k = 3; k < i; k++) v -= factor[i * n + k] * change[k];
            change[i] = v / factor[i * n + i];
        }
        for (int i = n - 1; i >= 3; i--)
        {
            float v = change[i];
            for (int k = i + 1; k < n; k++) v -= factor[k * n + i] * change[k];
            change[i] = v / factor[i * n + i];
            if (!float.IsFinite(change[i])) return false;
        }
        change[0] = change[1] = change[2] = 0f;
        return true;
    }

    // ------------------------------------------------------------------------------------------------ the answer

    /// <summary>Speed for this much air: past a metre as fast as you like, half a metre 30 km/h, 0.2 m 10 km/h.</summary>
    public static float SpeedFor(float air) =>
        air >= Comfort ? TightPlan.NoCap
        : air >= 0.5f ? (30f + (air - 0.5f) * 100f) / 3.6f
        : air >= 0.2f ? (10f + (air - 0.2f) / 0.3f * 20f) / 3.6f
        : (5f + MathF.Max(air - NoFit, 0f) / 0.15f * 5f) / 3.6f;

    private TightPlan Report(Way chosen, List<Vector3> path, Vector2[] raw, float from, float margin, bool untouched)
    {
        chosen.Middle.CopyTo(middle, 0);
        Walls();
        var r = Try(chosen.Knots, false, 1);
        Sweep();
        bool blocked = r.Least < NoFit;
        var verdict = blocked ? TightVerdict.Blocked : r.Least < margin - 0.02f ? TightVerdict.Tight : untouched ? TightVerdict.Clear : TightVerdict.Shifted;

        // Speeds: for the air, for the bends of a line of our own, and none past a stop. Then slowing down for them in time.
        int stop = blocked ? r.Stop : int.MaxValue;
        for (int i = zero; i < count; i++)
        {
            float v = SpeedFor(air[i]);
            if (!untouched) v = MathF.Min(v, MathF.Sqrt(Lateral * 1.25f / MathF.Max(MathF.Abs(turn[i]), 1e-4f)));
            fastest[i] = i >= stop ? 0f : v;
        }
        for (int i = count - 2; i >= zero; i--) fastest[i] = MathF.Min(fastest[i], MathF.Sqrt(fastest[i + 1] * fastest[i + 1] + 2f * Braking * Ds));

        var points = new List<Vector3>();
        var along = new List<float>();
        if (untouched)
        {
            // The given points themselves; only the first is where the truck is on it.
            points.Add(World(raw[0], high[zero]));
            along.Add(0f);
            float run = 0f, reach = (count - 1 - zero) * Ds;
            for (int i = 1; i < path.Count; i++)
            {
                run += Vector2.Distance(Flat(path[i - 1]), Flat(path[i]));
                if (run <= from + 0.05f) continue;
                if (run > from + reach && points.Count > 1) break;
                points.Add(path[i]);
                along.Add(run - from);
            }
        }
        else
            for (int i = zero; i < count; i += 2) { points.Add(World(line[i], high[i])); along.Add((i - zero) * Ds); }

        int n = points.Count;
        var offsets = new float[n]; var speeds = new float[n]; var airs = new float[n]; var bends = new float[n]; var pulls = new float[n];
        var swept = new (Vector3, Vector3)[n];
        for (int k = 0; k < n; k++)
        {
            float x = Math.Clamp(along[k] / Ds, 0f, count - 1 - zero);
            int i = zero + (int)x;
            speeds[k] = fastest[i];
            airs[k] = air[i];
            bends[k] = turned[i];
            pulls[k] = untouched ? 0f : pull[i];
            Vector2 side = Side(way[i]);
            swept[k] = (World(at[i] + side * sweptLeft[i], high[i]), World(at[i] + side * sweptRight[i], high[i]));
            if (!untouched)
            {
                // Off the path as it was given, not off the rounded one.
                int a = Math.Max(i - zero - 1, 0), b = Math.Min(i - zero + 1, raw.Length - 1);
                offsets[k] = Vector2.Dot(line[i] - raw[i - zero], Side(Vector2.Normalize(raw[b] - raw[a])));
            }
        }

        Pinch? pinch = null;
        var ghost = Array.Empty<Box>();
        float ghostY = 0f;
        if (r.Least < Comfort)
        {
            int spot = Math.Clamp(r.Bin / 2, 0, count - 1), step = r.Step;
            Vector2 p = r.LeftSide ? wallLeft[r.Bin] : wallRight[r.Bin];
            pinch = new Pinch((spot - zero) * Ds - (units[0].Front - units[0].Pull), World(Finite(p) ? p : line[spot], high[spot]), r.LeftAir, r.RightAir, r.Unit);
            start.CopyTo(poses, 0);
            for (int i = zero + 1; i <= step; i++) input.Rig.Step(poses, line[i] + startOff * RigModel.Fade((i - zero) * Ds) + origin);
            ghost = new Box[units.Length];
            for (int u = 0; u < units.Length; u++) ghost[u] = input.Rig.BoxOf(u, poses[u]);
            ghostY = high[spot];
        }
        bool touching = false;
        for (int u = 0; u < units.Length; u++) touching |= touchLeft[u] > 0f || touchRight[u] > 0f;
        return new TightPlan
        {
            Verdict = verdict, Path = points.ToArray(), Along = along.ToArray(), Offset = offsets, Speeds = speeds, Air = airs, Swept = swept, Turned = bends, Pull = pulls,
            Pinch = pinch, Ghost = ghost, GhostY = ghostY, Touching = touching,
            StopAhead = blocked ? MathF.Max((stop - zero) * Ds - 0.5f, 0f) : null,
        };
    }

    private Vector3 World(Vector2 p, float y) => new(p.X + origin.X, y, p.Y + origin.Y);
}
