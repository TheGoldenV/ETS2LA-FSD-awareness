using System.Numerics;

namespace Autonomy;

/// <summary>
///  A road that crosses or joins the truck's path, seen from the junction outwards: Line starts where it meets the path and
///  runs away from it, against the traffic that comes along it.
/// </summary>
/// <param name="FromLeft">Traffic on it comes from the left.</param>
/// <param name="Speed">How fast they drive there, m/s.</param>
/// <param name="At">Metres along the truck's path, from its bumper, to where the paths meet.</param>
public sealed record Arm(IReadOnlyList<Vector3> Line, bool FromLeft, float Speed, float At);

/// <summary>What the driver can see of a crossing, now and from further on.</summary>
/// <param name="Left">Metres of the road on the left in sight from where the truck is, null when none comes from there.</param>
/// <param name="Needed">Metres it needs to see to cross without anyone having to brake hard (the longer of the two sides).</param>
/// <param name="Creep">Metres further on from where it sees enough. 0: here already. Null: nowhere short of the crossing road.</param>
/// <param name="BestAt">Metres further on to the best view there is before the crossing road.</param>
/// <param name="Cap">m/s it may drive now so that it can still stop short of the crossing road, never under a crawl (1.2), 999 when it sees enough.</param>
/// <param name="Edge">The scan ended before the view did, so there may be more to see (or to hide) than it says.</param>
public sealed record CrossView(float? Left, float? Right, float Needed, float? Creep, float BestAt, float Cap, bool Edge, string Reason);

/// <summary>
///  How far the driver can see past walls, buildings and standing vehicles, and how fast that allows. The world it looks at
///  is the obstacle field: objects with a solid part only. Hedges, trees and hills are not in it, so "nothing in the way"
///  means "nothing we know of". That is why it may slow the truck down but must never be a reason to go.
/// </summary>
public sealed class Sightline
{
    /// <summary>The driver sits this far behind the front bumper, this high above the road.</summary>
    public float EyeBack { get; init; } = 1.6f;
    /// <summary>
    ///  Height above the road at which it looks: between the driver's eyes (2.5 m) and the side windows of a car (1 m), so
    ///  a crash barrier or a low wall is looked over and a parked van is not.
    /// </summary>
    public float Height { get; init; } = 1.6f;
    /// <summary>How far around the truck the obstacle field reaches; beyond it nothing is known.</summary>
    public float Scanned { get; init; } = 150f;

    private const float Stopping = 3.5f, Reaction = 0.4f;   // m/s² it counts on when something turns up, and seconds before the brake bites
    private const float Hidden = 3.5f;                      // a stretch this long out of sight can hide a car; behind a pole it cannot
    private const float Crawl = 1.2f;

    private readonly ObstacleField field;
    private readonly IReadOnlyList<Box> standing;

    /// <param name="standing">Vehicles that do not move and are high enough to hide a car, seen from above.</param>
    public Sightline(ObstacleField field, IReadOnlyList<Box>? standing = null)
    {
        this.field = field;
        this.standing = standing ?? Array.Empty<Box>();
    }

    /// <summary>The speed from which it stops within so many metres.</summary>
    public static float StopsWithin(float metres, float decel = Stopping, float reaction = Reaction) =>
        metres <= 0f ? 0f : -decel * reaction + MathF.Sqrt(decel * decel * reaction * reaction + 2f * decel * metres);

    /// <summary>Can the driver's eye see a spot of the road?</summary>
    public bool Sees(Vector3 eye, Vector3 spot)
    {
        Vector2 a = Flat(eye), d = Flat(spot) - a;
        float far = d.Length();
        if (far < 1f) return true;
        Vector2 way = d / far;
        // The beam is level, so it is looked along at the lower of the two ends' heights when the road climbs or falls.
        if (field.Ray(a, way, MathF.Min(eye.Y, spot.Y) + Height, far - 1f) != null) return false;
        foreach (var box in standing)
            if (Cuts(box, a, way, far - 1f)) return false;
        return true;
    }

    /// <summary>
    ///  How far a line can be followed by eye before a stretch of it is hidden that could hold a car.
    ///  Edge: it was the end of the line or of the scan, not something in the way.
    /// </summary>
    public (float Metres, bool Edge) Along(Vector3 eye, IReadOnlyList<Vector3> line, float range, Vector2 scannedFrom)
    {
        const float step = 1.5f;
        float at = 0f, next = 0f, hiddenFrom = -1f;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector3 a = line[i], d = line[i + 1] - a;
            float len = Flat(d).Length();
            if (len < 1e-3f) continue;
            for (; next <= at + len; next += step)
            {
                Vector3 p = a + d * ((next - at) / len);
                if (next > range || Vector2.Distance(Flat(p), scannedFrom) > Scanned) return (hiddenFrom >= 0f ? hiddenFrom : next, hiddenFrom < 0f);
                if (Sees(eye, p)) hiddenFrom = -1f;
                else if (hiddenFrom < 0f) hiddenFrom = next;
                else if (next - hiddenFrom >= Hidden) return (hiddenFrom, false);
            }
            at += len;
        }
        return (hiddenFrom >= 0f ? hiddenFrom : at, hiddenFrom < 0f);
    }

    /// <summary>
    ///  A crossing where others have priority (or nobody has): how far it can see to both sides, from here and from every
    ///  metre further on, and how fast it may roll up to it.
    /// </summary>
    /// <param name="path">The way ahead of the front bumper.</param>
    /// <param name="arms">The roads that traffic can come from there.</param>
    /// <param name="line">Metres from the bumper to where the crossing road's traffic would hit the truck: never creep past it.</param>
    /// <param name="length">Length of the whole rig, metres.</param>
    public CrossView? Crossing(IReadOnlyList<Vector3> path, IReadOnlyList<Arm> arms, float line, float speed, float length)
    {
        if (arms.Count == 0 || path.Count < 2 || line < -1f) return null;
        // From a standstill, 0.9 m/s² over its own length and two lanes; quicker when it is still rolling.
        float width = 7f, clear = Clearing(MathF.Min(speed, 4f), length + width);
        float needed = arms.Max(a => a.Speed * (clear + 0.5f));
        Vector2 middle = Flat(path[0]);

        (float? Left, float? Right, bool Enough, bool Edge, float Share) From(float s)
        {
            Vector3 eye = Point(path, s - EyeBack);
            float? left = null, right = null;
            bool enough = true, edge = false;
            float share = 1f;
            foreach (var arm in arms)
            {
                float want = arm.Speed * (clear + 0.5f);
                var (m, e) = Along(eye, arm.Line, MathF.Max(want, 60f), middle);
                edge |= e && m < want;
                // Running out of road or of scan is not the same as being blocked: enough as far as anyone can tell.
                if (!e && m < want) { enough = false; share = MathF.Min(share, m / want); }
                if (arm.FromLeft) left = MathF.Min(left ?? 999f, m); else right = MathF.Min(right ?? 999f, m);
            }
            return (left, right, enough, edge, share);
        }

        var here = From(0f);
        if (here.Enough) return new(here.Left, here.Right, needed, 0f, 0f, 999f, here.Edge, "");
        float? creep = null;
        float best = 0f, bestShare = here.Share;
        for (float s = 0.5f; s <= MathF.Min(line, 25f); s += 0.5f)
        {
            var there = From(s);
            if (there.Enough) { creep = s; best = s; break; }
            if (there.Share > bestShare + 0.03f) (best, bestShare) = (s, there.Share);
        }
        // Slow enough to stop at the line, unless it can see enough before it. Never below a crawl: at a corner that stays
        // blind a truck has to feel its way out, and holding it there for ever is not this class's decision.
        float cap = MathF.Max(StopsWithin(line - 0.5f), Crawl);
        if (creep is { } c && c < line) cap = MathF.Max(cap, MathF.Min(StopsWithin(line - c), 4f));
        string side = (here.Left ?? 999f) <= (here.Right ?? 999f) ? "left" : "right";
        float seen = MathF.Min(here.Left ?? 999f, here.Right ?? 999f);
        string reason = $"blind to the {side}: {seen:F0} m in sight, {needed:F0} wanted" + (creep is { } m2 ? $", creep {m2:F1} m more" : ", no better view before the crossing");
        return new(here.Left, here.Right, needed, creep, best, cap, here.Edge, reason);
    }

    /// <summary>
    ///  Passing side roads and gaps that others should wait in: only a really blind one, right beside the lane, asks for less
    ///  speed. Cap: what still lets the truck stop, or be past, if someone noses out of it.
    /// </summary>
    /// <param name="arms">Their lines start where they meet the path.</param>
    /// <param name="floor">It never asks for less than this (m/s): they do have to wait.</param>
    public (float Cap, string Reason) Passing(IReadOnlyList<Vector3> path, IReadOnlyList<Arm> arms, float floor = 30f / 3.6f)
    {
        float cap = 999f;
        string reason = "";
        if (path.Count < 2) return (cap, reason);
        foreach (var arm in arms)
        {
            if (arm.At is < 3f or > 70f) continue;
            Vector3 eye = Point(path, -EyeBack);
            // Someone who noses out is seen when their front is, about 5 m short of the truck's path.
            var (seen, edge) = Along(eye, arm.Line, 25f, Flat(path[0]));
            if (edge || seen > 7f) continue;
            float may = MathF.Max(floor, StopsWithin(arm.At, 5f));
            if (may >= cap) continue;
            cap = may;
            reason = $"blind side road on the {(arm.FromLeft ? "left" : "right")} in {arm.At:F0} m";
        }
        return (cap, reason);
    }

    /// <summary>
    ///  Fast enough to stop within what can be seen of its own way: round a walled bend, into a tunnel mouth. 999 when the
    ///  view reaches as far as the scan or the line does.
    /// </summary>
    public (float Cap, float Seen, string Reason) Ahead(IReadOnlyList<Vector3> path, float speed)
    {
        if (path.Count < 2) return (999f, 0f, "");
        var (seen, edge) = Along(Point(path, -EyeBack), path, 200f, Flat(path[0]));
        if (edge) return (999f, seen, "");
        float cap = MathF.Max(StopsWithin(seen - 4f, 4.5f), 20f / 3.6f);
        return (cap, seen, cap < speed ? $"only {seen:F0} m of the road in sight" : "");
    }

    private static float Clearing(float speed, float metres)
    {
        const float pull = 0.9f;
        return (-speed + MathF.Sqrt(speed * speed + 2f * pull * metres)) / pull;
    }

    // A point so far along a line; before its start, straight back from it.
    private static Vector3 Point(IReadOnlyList<Vector3> line, float at)
    {
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector3 d = line[i + 1] - line[i];
            float len = Flat(d).Length();
            if (len < 1e-3f) continue;
            if (at <= len) return line[i] + d * (at / len);
            at -= len;
        }
        return line[^1];
    }

    // Does a beam pass through a box?
    private static bool Cuts(in Box box, Vector2 from, Vector2 way, float range)
    {
        Vector2 d = from - box.Centre, r = box.Right;
        float x = Vector2.Dot(d, box.Forward), y = Vector2.Dot(d, r), dx = Vector2.Dot(way, box.Forward), dy = Vector2.Dot(way, r);
        float t0 = 0f, t1 = range;
        return Slab(x, dx, box.HalfLength, ref t0, ref t1) && Slab(y, dy, box.HalfWidth, ref t0, ref t1) && t0 < t1;
    }

    // Narrows a beam to the part between two parallel sides, half apart from the middle.
    private static bool Slab(float at, float way, float half, ref float t0, ref float t1)
    {
        if (MathF.Abs(way) < 1e-5f) return MathF.Abs(at) <= half;
        float a = (-half - at) / way, b = (half - at) / way;
        t0 = MathF.Max(t0, MathF.Min(a, b));
        t1 = MathF.Min(t1, MathF.Max(a, b));
        return true;
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
}
