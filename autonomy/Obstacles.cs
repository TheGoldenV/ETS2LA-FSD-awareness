using System.Numerics;

namespace Autonomy;

/// <summary>One solid spot of the world: a 10 cm column at X, Z that is solid from Lo to Hi (world heights).</summary>
public readonly record struct Column(float X, float Z, float Lo, float Hi);

/// <summary>A truck or trailer seen from above: middle, the way it points (unit), half its length and half its width.</summary>
public readonly record struct Box(Vector2 Centre, Vector2 Forward, float HalfLength, float HalfWidth)
{
    /// <summary>To the right of Forward (x east, z south, as the game has it).</summary>
    public Vector2 Right => new(-Forward.Y, Forward.X);

    /// <summary>Whether they touch, or come closer than this.</summary>
    public bool Overlaps(in Box b, float margin = 0f) =>
        !(Apart(Forward, this, b, margin) || Apart(Right, this, b, margin) || Apart(b.Forward, this, b, margin) || Apart(b.Right, this, b, margin));

    private static bool Apart(Vector2 axis, in Box a, in Box b, float margin) => MathF.Abs(Vector2.Dot(b.Centre - a.Centre, axis)) > a.Half(axis) + b.Half(axis) + margin;
    private float Half(Vector2 axis) => HalfLength * MathF.Abs(Vector2.Dot(Forward, axis)) + HalfWidth * MathF.Abs(Vector2.Dot(Right, axis));
}

/// <summary>
///  Everything solid around the truck that does not move: booths, poles, walls, rails. Built once from the game's own
///  collision shapes, then only read (safe from any thread). Coordinates are the game's: X east, Y up, Z south.
/// </summary>
public sealed class ObstacleField
{
    public const float Cell = 0.1f;
    private const float Bucket = 4f;

    /// <summary>What counts as solid for a truck, in metres above the road it stands on: kerbs below, roofs above do not.</summary>
    public const float Low = 0.35f, High = 4.1f;

    private readonly Column[] columns;                       // sorted by bucket
    private readonly Dictionary<(int, int), (int From, int To)> buckets;

    public static readonly ObstacleField Empty = new(Array.Empty<Column>());

    public ObstacleField(IEnumerable<Column> all)
    {
        columns = all.OrderBy(c => Key(c.X)).ThenBy(c => Key(c.Z)).ToArray();
        buckets = new();
        for (int i = 0; i < columns.Length;)
        {
            var key = (Key(columns[i].X), Key(columns[i].Z));
            int from = i;
            while (i < columns.Length && (Key(columns[i].X), Key(columns[i].Z)) == key) i++;
            buckets[key] = (from, i);
        }
    }

    private ObstacleField(Column[] sorted, Dictionary<(int, int), (int From, int To)> where) => (columns, buckets) = (sorted, where);

    /// <summary>
    ///  One field out of the columns of many objects (see ObstacleBuilder.Columns). Much quicker than starting from
    ///  triangles: each object is worked out once and kept, only the putting together is done again as the truck moves.
    /// </summary>
    public static ObstacleField Join(IReadOnlyList<Column[]> parts)
    {
        // Two passes: count what falls into each bucket, then put every column straight into its place.
        var slots = new Dictionary<(int, int), int>();
        var counts = new List<int>();
        int total = 0;
        foreach (var part in parts) total += part.Length;
        var slot = System.Buffers.ArrayPool<int>.Shared.Rent(total);
        int n = 0;
        foreach (var part in parts)
        {
            (int, int) last = default;
            int lastSlot = -1;
            foreach (ref readonly var c in part.AsSpan())
            {
                var key = (Key(c.X), Key(c.Z));
                if (lastSlot < 0 || key != last)
                {
                    if (!slots.TryGetValue(key, out lastSlot)) { slots[key] = lastSlot = counts.Count; counts.Add(0); }
                    last = key;
                }
                counts[lastSlot]++;
                slot[n++] = lastSlot;
            }
        }
        var next = new int[counts.Count];
        for (int i = 1; i < next.Length; i++) next[i] = next[i - 1] + counts[i - 1];
        var where = new Dictionary<(int, int), (int, int)>(slots.Count);
        foreach (var (key, s) in slots) where[key] = (next[s], next[s] + counts[s]);
        var all = new Column[total];
        n = 0;
        foreach (var part in parts)
            foreach (ref readonly var c in part.AsSpan()) all[next[slot[n++]]++] = c;
        System.Buffers.ArrayPool<int>.Shared.Return(slot);
        return new ObstacleField(all, where);
    }

    public int Count => columns.Length;
    public ReadOnlySpan<Column> All => columns;

    private static int Key(float v) => (int)MathF.Floor(v / Bucket);

    /// <summary>Solid between Low and top above a road at height y?</summary>
    public static bool Blocks(in Column c, float y, float top = High) => c.Hi > y + Low && c.Lo < y + top;

    /// <summary>Every column within radius of a point that would block a truck standing at height y.</summary>
    public IEnumerable<Column> Near(Vector2 at, float radius, float y, float top = High)
    {
        int x0 = Key(at.X - radius), x1 = Key(at.X + radius), z0 = Key(at.Y - radius), z1 = Key(at.Y + radius);
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++)
                if (buckets.TryGetValue((x, z), out var b))
                    for (int i = b.From; i < b.To; i++)
                    {
                        var c = columns[i];
                        float dx = c.X - at.X, dz = c.Z - at.Y;
                        if (dx * dx + dz * dz <= radius * radius && Blocks(c, y, top)) yield return c;
                    }
    }

    /// <summary>
    ///  Room beside a box: metres of air on its left and right, up to reach; below 0 it stands that deep in something.
    ///  Only what lies alongside it (within its length) counts.
    /// </summary>
    public (float Left, float Right) Room(in Box box, float y, float reach = 3f, float top = High)
    {
        float left = reach, right = reach;
        Vector2 r = box.Right;
        float radius = MathF.Sqrt(box.HalfLength * box.HalfLength + (box.HalfWidth + reach) * (box.HalfWidth + reach));
        int x0 = Key(box.Centre.X - radius), x1 = Key(box.Centre.X + radius), z0 = Key(box.Centre.Y - radius), z1 = Key(box.Centre.Y + radius);
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++)
                if (buckets.TryGetValue((x, z), out var b))
                    for (int i = b.From; i < b.To; i++)
                    {
                        ref readonly var c = ref columns[i];
                        if (!Blocks(c, y, top)) continue;
                        var d = new Vector2(c.X - box.Centre.X, c.Z - box.Centre.Y);
                        if (MathF.Abs(Vector2.Dot(d, box.Forward)) > box.HalfLength) continue;
                        float side = Vector2.Dot(d, r);
                        if (side >= 0f) right = MathF.Min(right, side - box.HalfWidth);
                        else left = MathF.Min(left, -side - box.HalfWidth);
                    }
        return (left, right);
    }

    /// <summary>Does the box, grown by margin on every side, touch anything?</summary>
    public bool Hits(in Box box, float y, float margin = 0f, float top = High)
    {
        float hl = box.HalfLength + margin, hw = box.HalfWidth + margin, radius = MathF.Sqrt(hl * hl + hw * hw);
        Vector2 r = box.Right;
        int x0 = Key(box.Centre.X - radius), x1 = Key(box.Centre.X + radius), z0 = Key(box.Centre.Y - radius), z1 = Key(box.Centre.Y + radius);
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++)
                if (buckets.TryGetValue((x, z), out var b))
                    for (int i = b.From; i < b.To; i++)
                    {
                        ref readonly var c = ref columns[i];
                        if (!Blocks(c, y, top)) continue;
                        var d = new Vector2(c.X - box.Centre.X, c.Z - box.Centre.Y);
                        if (MathF.Abs(Vector2.Dot(d, box.Forward)) <= hl && MathF.Abs(Vector2.Dot(d, r)) <= hw) return true;
                    }
        return false;
    }

    /// <summary>A laser beam: how far it gets from a point (at world height h) before it meets something solid. Null: nothing in range.</summary>
    public float? Ray(Vector2 from, Vector2 direction, float h, float range)
    {
        // Bucket by bucket along the beam; inside a bucket, the nearest column the beam passes within 8 cm.
        float best = range + 1f;
        const float thick = 0.08f;
        float t = 0f;
        (int, int) last = (int.MinValue, 0);
        while (t <= range && t < best + Bucket)
        {
            Vector2 p = from + direction * t;
            for (int ox = -1; ox <= 1; ox += 2)
            {
                // The beam grazes neighbouring buckets: look on both sides of it.
                Vector2 q = p + new Vector2(-direction.Y, direction.X) * (ox * thick);
                var key = (Key(q.X), Key(q.Y));
                if (key == last) continue;
                last = key;
                if (!buckets.TryGetValue(key, out var b)) continue;
                for (int i = b.From; i < b.To; i++)
                {
                    ref readonly var c = ref columns[i];
                    if (c.Lo > h || c.Hi < h) continue;
                    float dx = c.X - from.X, dz = c.Z - from.Y;
                    float along = dx * direction.X + dz * direction.Y;
                    if (along <= 0f || along >= best) continue;
                    if (MathF.Abs(dx * direction.Y - dz * direction.X) <= thick) best = along;
                }
            }
            t += 1f;
        }
        return best <= range ? best : null;
    }
}

/// <summary>Turns collision triangles into columns. Flat ground is left out: only what a bumper can meet is kept.</summary>
public sealed class ObstacleBuilder
{
    private readonly Dictionary<(int, int), List<(float Lo, float Hi)>> cells = new();

    public int Triangles { get; private set; }

    /// <summary>Adds one triangle (world coordinates).</summary>
    public void Add(Vector3 a, Vector3 b, Vector3 c)
    {
        Vector3 n = Vector3.Cross(b - a, c - a);
        float len = n.Length();
        if (len < 1e-6f) return;
        // Roads, floors, roofs: flat ones cannot be driven into from the side (their edges come with the walls below).
        if (MathF.Abs(n.Y) / len > 0.75f) return;
        Triangles++;
        const float s = ObstacleField.Cell;
        // Slice it into 10 cm strips along its longer side seen from above, and take each strip's extent.
        float dx = MathF.Max(a.X, MathF.Max(b.X, c.X)) - MathF.Min(a.X, MathF.Min(b.X, c.X));
        float dz = MathF.Max(a.Z, MathF.Max(b.Z, c.Z)) - MathF.Min(a.Z, MathF.Min(b.Z, c.Z));
        bool alongX = dx >= dz;
        float P(Vector3 v) => alongX ? v.X : v.Z;
        float Q(Vector3 v) => alongX ? v.Z : v.X;
        int from = (int)MathF.Floor(MathF.Min(P(a), MathF.Min(P(b), P(c))) / s), to = (int)MathF.Floor(MathF.Max(P(a), MathF.Max(P(b), P(c))) / s);
        if (to - from > 20000) return; // broken data
        Span<Vector3> poly = stackalloc Vector3[12], next = stackalloc Vector3[12];
        for (int i = from; i <= to; i++)
        {
            poly[0] = a; poly[1] = b; poly[2] = c;
            int count = Clip(poly, 3, next, alongX, i * s, true);
            count = Clip(next, count, poly, alongX, (i + 1) * s, false);
            if (count == 0) continue;
            float q0 = float.MaxValue, q1 = float.MinValue, y0 = float.MaxValue, y1 = float.MinValue;
            for (int k = 0; k < count; k++)
            {
                q0 = MathF.Min(q0, Q(poly[k])); q1 = MathF.Max(q1, Q(poly[k]));
                y0 = MathF.Min(y0, poly[k].Y); y1 = MathF.Max(y1, poly[k].Y);
            }
            int j0 = (int)MathF.Floor(q0 / s), j1 = (int)MathF.Floor(q1 / s);
            for (int j = j0; j <= j1; j++)
            {
                var key = alongX ? (i, j) : (j, i);
                if (!cells.TryGetValue(key, out var list)) cells[key] = list = new(2);
                Merge(list, y0, y1);
            }
        }
    }

    private static void Merge(List<(float Lo, float Hi)> list, float lo, float hi)
    {
        for (int i = 0; i < list.Count; i++)
        {
            if (hi < list[i].Lo - 0.05f || lo > list[i].Hi + 0.05f) continue;
            lo = MathF.Min(lo, list[i].Lo); hi = MathF.Max(hi, list[i].Hi);
            list.RemoveAt(i);
            i = -1; // it may now reach another one
        }
        list.Add((lo, hi));
    }

    // Keeps the part of a polygon on one side of a line.
    private static int Clip(ReadOnlySpan<Vector3> src, int count, Span<Vector3> dst, bool alongX, float at, bool above)
    {
        int n = 0;
        for (int i = 0; i < count; i++)
        {
            Vector3 p = src[i], q = src[(i + 1) % count];
            float dp = (alongX ? p.X : p.Z) - at, dq = (alongX ? q.X : q.Z) - at;
            if (!above) { dp = -dp; dq = -dq; }
            if (dp >= 0f) dst[n++] = p;
            if (dp >= 0f != dq >= 0f) dst[n++] = p + (q - p) * (dp / (dp - dq));
        }
        return n;
    }

    public IEnumerable<Column> Columns()
    {
        const float s = ObstacleField.Cell;
        foreach (var ((x, z), list) in cells)
            foreach (var (lo, hi) in list)
                if (hi - lo > 0.02f) yield return new Column((x + 0.5f) * s, (z + 0.5f) * s, lo, hi);
    }

    public ObstacleField Build() => new(Columns());

    /// <summary>Puts finished columns in as they are.</summary>
    public void Add(IEnumerable<Column> columns)
    {
        const float s = ObstacleField.Cell;
        foreach (var c in columns)
        {
            var key = ((int)MathF.Floor(c.X / s), (int)MathF.Floor(c.Z / s));
            if (!cells.TryGetValue(key, out var list)) cells[key] = list = new(2);
            Merge(list, c.Lo, c.Hi);
        }
    }

    /// <summary>
    ///  The columns of one object, from its triangles (three world corners each). Unlike Add, a sloping face is cut cell
    ///  by cell: Add gives every cell across a slope the height range of the whole slope, which turns the arch of a tunnel
    ///  or the side of a bank into a solid block, over the road too.
    /// </summary>
    public static Column[] Columns(ReadOnlySpan<Vector3> corners)
    {
        const float s = ObstacleField.Cell;
        var keys = new List<long>();
        var spans = new List<(float Lo, float Hi)>();
        Span<Vector3> one = stackalloc Vector3[16], two = stackalloc Vector3[16], cell = stackalloc Vector3[16], rest = stackalloc Vector3[16];
        for (int t = 0; t + 2 < corners.Length; t += 3)
        {
            Vector3 a = corners[t], b = corners[t + 1], c = corners[t + 2];
            Vector3 normal = Vector3.Cross(b - a, c - a);
            float size = normal.Length();
            if (!(size >= 1e-6f) || MathF.Abs(normal.Y) / size > 0.75f) continue;
            float dx = MathF.Max(a.X, MathF.Max(b.X, c.X)) - MathF.Min(a.X, MathF.Min(b.X, c.X));
            float dz = MathF.Max(a.Z, MathF.Max(b.Z, c.Z)) - MathF.Min(a.Z, MathF.Min(b.Z, c.Z));
            bool alongX = dx >= dz;
            float p0 = alongX ? MathF.Min(a.X, MathF.Min(b.X, c.X)) : MathF.Min(a.Z, MathF.Min(b.Z, c.Z));
            int from = (int)MathF.Floor(p0 / s), to = (int)MathF.Floor((p0 + (alongX ? dx : dz)) / s);
            if (to - from > 20000) continue; // broken data
            for (int i = from; i <= to; i++)
            {
                one[0] = a; one[1] = b; one[2] = c;
                int count = Clip(one, 3, two, alongX, i * s, true);
                count = Clip(two, count, one, alongX, (i + 1) * s, false);
                if (count == 0) continue;
                float q0 = float.MaxValue, q1 = float.MinValue;
                for (int k = 0; k < count; k++)
                {
                    float q = alongX ? one[k].Z : one[k].X;
                    q0 = MathF.Min(q0, q); q1 = MathF.Max(q1, q);
                }
                int j0 = (int)MathF.Floor(q0 / s), j1 = (int)MathF.Floor(q1 / s);
                for (int j = j0; j <= j1; j++)
                {
                    ReadOnlySpan<Vector3> inside = one[..count];
                    if (j1 > j0)
                    {
                        int left = Clip(one, count, rest, !alongX, j * s, true);
                        left = Clip(rest, left, cell, !alongX, (j + 1) * s, false);
                        if (left == 0) continue;
                        inside = cell[..left];
                    }
                    float y0 = float.MaxValue, y1 = float.MinValue;
                    foreach (var v in inside) { y0 = MathF.Min(y0, v.Y); y1 = MathF.Max(y1, v.Y); }
                    int x = alongX ? i : j, z = alongX ? j : i;
                    keys.Add((long)x << 32 | (uint)z);
                    spans.Add((y0, y1));
                }
            }
        }
        if (keys.Count == 0) return Array.Empty<Column>();
        long[] key = keys.ToArray();
        var span = spans.ToArray();
        Array.Sort(key, span);
        var done = new List<Column>(key.Length / 2);
        for (int i = 0; i < key.Length;)
        {
            int end = i + 1;
            while (end < key.Length && key[end] == key[i]) end++;
            Array.Sort(span, i, end - i);
            float x = ((int)(key[i] >> 32) + 0.5f) * s, z = ((int)key[i] + 0.5f) * s, lo = span[i].Lo, hi = span[i].Hi;
            for (int k = i + 1; k < end; k++)
            {
                if (span[k].Lo > hi + 0.05f)
                {
                    if (hi - lo > 0.02f) done.Add(new Column(x, z, lo, hi));
                    (lo, hi) = span[k];
                }
                else hi = MathF.Max(hi, span[k].Hi);
            }
            if (hi - lo > 0.02f) done.Add(new Column(x, z, lo, hi));
            i = end;
        }
        return done.ToArray();
    }
}
