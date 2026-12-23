using System.Numerics;

namespace Autonomy;

/// <summary>Something above the road.</summary>
/// <param name="Ahead">Metres along the path from its first point.</param>
/// <param name="At">Its lowest point there (world).</param>
/// <param name="Clearance">Metres between the road and it: what a bridge sign would say.</param>
public sealed record Low(float Ahead, Vector3 At, float Clearance);

/// <summary>What is above the way ahead. Lowest: the lowest thing at all. Hit: the first one the rig does not fit under.</summary>
public sealed record Ceiling(Low? Lowest, Low? Hit)
{
    public static readonly Ceiling Open = new(null, null);
}

/// <summary>
///  The undersides of roofs, bridges and tunnels: the flat triangles an ObstacleBuilder leaves out. Kept as they are, sorted
///  into squares; roads and floors come along with them, and do not matter because only what is well above the path counts.
/// </summary>
public sealed class Overhead
{
    private const float Square = 8f;
    private readonly List<(Vector3 A, Vector3 B, Vector3 C)> flat = new();
    private readonly Dictionary<(int, int), List<int>> squares = new();

    public static readonly Overhead Empty = new();

    public int Count => flat.Count;

    private static int Key(float v) => (int)MathF.Floor(v / Square);

    /// <summary>The flat ones among an object's triangles (three corners each): exactly those ObstacleBuilder.Columns skips.</summary>
    public static Vector3[] Flat(ReadOnlySpan<Vector3> corners)
    {
        var some = new List<Vector3>();
        for (int i = 0; i + 2 < corners.Length; i += 3)
        {
            Vector3 n = Vector3.Cross(corners[i + 1] - corners[i], corners[i + 2] - corners[i]);
            float len = n.Length();
            if (len >= 1e-6f && MathF.Abs(n.Y) / len > 0.75f) some.AddRange(corners.Slice(i, 3));
        }
        return some.ToArray();
    }

    /// <summary>Adds what Flat gave.</summary>
    public void Add(ReadOnlySpan<Vector3> corners)
    {
        for (int i = 0; i + 2 < corners.Length; i += 3) Add(corners[i], corners[i + 1], corners[i + 2]);
    }

    /// <summary>Adds one flat triangle (world coordinates). Only while building: afterwards it is read from other threads.</summary>
    public void Add(Vector3 a, Vector3 b, Vector3 c)
    {
        Vector3 min = Vector3.Min(a, Vector3.Min(b, c)), max = Vector3.Max(a, Vector3.Max(b, c));
        if (!(max.X - min.X < 2000f && max.Z - min.Z < 2000f)) return; // broken data
        int index = flat.Count;
        flat.Add((a, b, c));
        for (int x = Key(min.X); x <= Key(max.X); x++)
            for (int z = Key(min.Z); z <= Key(max.Z); z++)
            {
                if (!squares.TryGetValue((x, z), out var list)) squares[(x, z)] = list = new();
                list.Add(index);
            }
    }

    /// <summary>Every triangle in the squares a circle touches (each once).</summary>
    public IEnumerable<(Vector3 A, Vector3 B, Vector3 C)> Near(Vector2 at, float radius)
    {
        if (flat.Count == 0) yield break;
        var seen = new HashSet<int>();
        for (int x = Key(at.X - radius); x <= Key(at.X + radius); x++)
            for (int z = Key(at.Y - radius); z <= Key(at.Y + radius); z++)
                if (squares.TryGetValue((x, z), out var list))
                    foreach (int i in list)
                        if (seen.Add(i)) yield return flat[i];
    }
}

/// <summary>Will it fit under? Looks for the lowest thing above the strip of road the rig will use.</summary>
public static class Headroom
{
    /// <summary>
    ///  Things whose underside is lower than this above the road are not a ceiling but something to steer around or wait for
    ///  (a barrier arm, a sign): the obstacle check has those.
    /// </summary>
    public const float From = 2.5f;

    /// <summary>Higher than this is of no interest to anyone.</summary>
    public const float To = 9f;

    /// <summary>Air wanted above the load. The truck rocks, and the road's height is known to a few centimetres.</summary>
    public const float Margin = 0.1f;

    /// <summary>Looks along the whole path.</summary>
    /// <param name="path">Points on the road, front to back of the plan, with the road's height as Y.</param>
    /// <param name="halfWidth">Half the width of the widest unit (LoadBox.HalfWidth).</param>
    /// <param name="height">Height of the highest unit (LoadBox.Height).</param>
    /// <param name="edges">The obstacle field: it has the edges of roofs and bridges, down to thin beams.</param>
    /// <param name="roofs">Their undersides, for roofs that have no edge in the way. Overhead.Empty if there are none.</param>
    public static Ceiling Ahead(IReadOnlyList<Vector3> path, float halfWidth, float height, ObstacleField edges, Overhead roofs)
    {
        Low? lowest = null, hit = null;
        float gone = 0f;
        Span<Vector3> poly = stackalloc Vector3[16], next = stackalloc Vector3[16];
        for (int i = 0; i + 1 < path.Count; i++)
        {
            Vector3 p = path[i], q = path[i + 1];
            Vector2 start = new(p.X, p.Z), way = new Vector2(q.X, q.Z) - start;
            float length = way.Length();
            if (length < 0.01f) continue;
            way /= length;
            Vector2 right = new(-way.Y, way.X), middle = start + way * (length / 2f);
            float radius = MathF.Sqrt(length * length / 4f + halfWidth * halfWidth), rise = (q.Y - p.Y) / length, along0 = gone;

            void Seen(float along, Vector3 at)
            {
                float clearance = at.Y - (p.Y + rise * along);
                if (clearance < From || clearance > To) return;
                if (lowest == null || clearance < lowest.Clearance) lowest = new(along0 + along, at, clearance);
                if (clearance < height + Margin && (hit == null || along0 + along < hit.Ahead)) hit = new(along0 + along, at, clearance);
            }

            float bottom = MathF.Min(p.Y, q.Y), top = To + MathF.Abs(q.Y - p.Y);
            foreach (var c in edges.Near(middle, radius, bottom, top))
            {
                Vector2 d = new(c.X - start.X, c.Z - start.Y);
                float along = Vector2.Dot(d, way);
                if (along >= 0f && along <= length && MathF.Abs(Vector2.Dot(d, right)) <= halfWidth) Seen(along, new(c.X, c.Lo, c.Z));
            }

            foreach (var (a, b, c) in roofs.Near(middle, radius))
            {
                if (MathF.Max(a.Y, MathF.Max(b.Y, c.Y)) < bottom + From || MathF.Min(a.Y, MathF.Min(b.Y, c.Y)) > bottom + top) continue;
                // The part of the triangle over this stretch of the strip: in (along, height, side) coordinates, cut on four sides.
                poly[0] = Local(a); poly[1] = Local(b); poly[2] = Local(c);
                int n = Cut(poly, 3, next, Vector3.UnitX, 0f);
                n = Cut(next, n, poly, -Vector3.UnitX, -length);
                n = Cut(poly, n, next, Vector3.UnitZ, -halfWidth);
                n = Cut(next, n, poly, -Vector3.UnitZ, -halfWidth);
                if (n == 0) continue;
                // Where a slope comes down to the road it is no longer a ceiling. (It still is where it is higher.)
                bool above = true;
                for (int k = 0; k < n; k++) above &= poly[k].Y - (p.Y + rise * poly[k].X) >= From;
                if (!above) continue;
                for (int k = 0; k < n; k++)
                {
                    Vector2 w = start + way * poly[k].X + right * poly[k].Z;
                    Seen(poly[k].X, new(w.X, poly[k].Y, w.Y));
                }
            }
            gone += length;

            Vector3 Local(Vector3 v)
            {
                Vector2 d = new(v.X - start.X, v.Z - start.Y);
                return new(Vector2.Dot(d, way), v.Y, Vector2.Dot(d, right));
            }
        }
        return new(lowest, hit);
    }

    // Keeps the part of a polygon where dot(v, normal) >= at.
    private static int Cut(ReadOnlySpan<Vector3> from, int count, Span<Vector3> to, Vector3 normal, float at)
    {
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Vector3 p = from[i], q = from[(i + 1) % count];
            float dp = Vector3.Dot(p, normal) - at, dq = Vector3.Dot(q, normal) - at;
            if (dp >= 0f) to[n++] = p;
            if (dp >= 0f != dq >= 0f) to[n++] = p + (q - p) * (dp / (dp - dq));
        }
        return n;
    }
}
