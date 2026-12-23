using System.Numerics;
using System.Runtime.InteropServices;

namespace Autonomy;

/// <summary>
///  The solid things around the truck as soft shapes for the Visualization page, the way a Tesla shows what it cannot name.
///  The world is cut into squares of 16 m that never change: each is worked out once, sent once, and kept by the page.
/// </summary>
public sealed class Shapes
{
    public const float Cell = 0.5f, Square = 16f, Reach = 88f;
    public const int Nodes = 35;            // 32 steps, and one more on each side so that the light on the edges matches the neighbour's
    private const int Steps = 32, Soft = 4; // the smoothing reaches 4 nodes
    private const int Wide = Nodes + 2 * Soft;
    private const float Tallest = 4f, Overhead = 2.2f, Core = 0.36f, Edge = 1f; // full height up to 0.36 m from it (never between two nodes), nothing from 1 m

    /// <summary>A square as the page gets it. Data is null when there is nothing in it.</summary>
    public sealed record Tile(int X, int Z, int Version, string? Data, bool Rough) { public (int, int) Key => (X, Z); }

    private static readonly float[] Near = Kernel(1, 0.8f), Far = Kernel(Soft, 2f);
    private readonly Dictionary<(int X, int Z), Tile> tiles = new();
    private int versions;

    public IReadOnlyCollection<Tile> Tiles => tiles.Values;
    public void Clear() => tiles.Clear();

    /// <summary>Works out what came into reach, the nearest first and only a few at a time.</summary>
    /// <param name="ground">Points on the road: what stands on it is told from what hangs over it by these.</param>
    /// <returns>How many squares were worked out.</returns>
    public int Step(Scenery.Scene scene, Vector2 at, IReadOnlyList<Vector3> ground, int most = 3)
    {
        if (ground.Count == 0) return 0;
        foreach (var key in tiles.Keys.Where(k => Vector2.Distance(Middle(k), at) > Reach + 2 * Square).ToList()) tiles.Remove(key);
        int x0 = (int)MathF.Floor((at.X - Reach) / Square), x1 = (int)MathF.Floor((at.X + Reach) / Square), z0 = (int)MathF.Floor((at.Y - Reach) / Square), z1 = (int)MathF.Floor((at.Y + Reach) / Square);
        var todo = new List<((int X, int Z) Key, float Away)>();
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++)
            {
                float away = Vector2.Distance(Middle((x, z)), at);
                if (away > Reach || !scene.Covers(Middle((x, z)), Square)) continue;
                // From far off the height of the road there is a guess: once more from nearby.
                if (!tiles.TryGetValue((x, z), out var known) || known.Rough && away < 35f) todo.Add(((x, z), away));
            }
        int made = 0;
        foreach (var (key, away) in todo.OrderBy(t => t.Away).Take(most))
        {
            string? data = Make(scene.Field, key.X, key.Z, ground);
            made++;
            tiles[key] = tiles.TryGetValue(key, out var old) && old.Data == data ? old with { Rough = false } : new Tile(key.X, key.Z, ++versions, data, away > 45f);
        }
        return made;
    }

    // Used again for every square: made anew they were a tenth of what the whole plugin threw away.
    [ThreadStatic] private static float[]? work, work2, work3, work4, work5;
    [ThreadStatic] private static short[]? result;

    private static Vector2 Middle((int X, int Z) k) => new((k.X + 0.5f) * Square, (k.Z + 0.5f) * Square);

    /// <summary>For each node its height above the foot of what stands there and the height of that foot, both in cm: 16 bits each, as base64.</summary>
    public static string? Make(ObstacleField field, int tx, int tz, IReadOnlyList<Vector3> ground)
    {
        float ox = tx * Square - Cell * (1 + Soft), oz = tz * Square - Cell * (1 + Soft);
        var middle = Middle((tx, tz));
        float road = Road(ground, middle), reach = Square * 0.75f + 3f;
        // Only the road near here matters: a point further off than this is nowhere in the square the nearest one.
        float nearest = ground.Min(g => Vector2.Distance(new(g.X, g.Z), middle));
        ground = ground.Where(g => Vector2.Distance(new(g.X, g.Z), middle) <= nearest + 2 * reach).ToList();
        // For each node how far the next solid thing is, its top and its foot.
        float[] away = work ??= new float[Wide * Wide], top = work2 ??= new float[Wide * Wide], foot = work3 ??= new float[Wide * Wide];
        Array.Clear(top); Array.Clear(foot);
        Array.Fill(away, Edge);
        bool any = false;
        foreach (var c in field.Near(middle, reach, road - 3f, 10f))
        {
            float u = (c.X - ox) / Cell, w = (c.Z - oz) / Cell;
            if (u < -1 || w < -1 || u > Wide || w > Wide) continue;
            float y = Road(ground, new(c.X, c.Z));
            if (!ObstacleField.Blocks(c, y, Overhead)) continue;
            float hi = MathF.Min(c.Hi, y + Tallest), lo = MathF.Max(c.Lo, y - 0.5f);
            for (int j = Math.Max(0, (int)w - 1); j <= Math.Min(Wide - 1, (int)w + 2); j++)
                for (int i = Math.Max(0, (int)u - 1); i <= Math.Min(Wide - 1, (int)u + 2); i++)
                {
                    float d = MathF.Sqrt((i - u) * (i - u) + (j - w) * (j - w)) * Cell;
                    if (d >= Edge) continue;
                    int n = j * Wide + i;
                    if (away[n] >= Edge) (top[n], foot[n]) = (hi, lo);
                    else { if (d <= Core) top[n] = MathF.Max(top[n], hi); foot[n] = MathF.Min(foot[n], lo); }
                    away[n] = MathF.Min(away[n], d);
                    any = true;
                }
        }
        if (!any) return null;
        Fill(away, top, foot);

        var tall = work4 ??= new float[Wide * Wide];
        for (int n = 0; n < tall.Length; n++)
        {
            float s = Math.Clamp((Edge - away[n]) / (Edge - Core), 0f, 1f);
            tall[n] = (top[n] - foot[n]) * s * s * (3 - 2 * s);
        }
        var data = result ??= new short[Nodes * Nodes * 2];
        Array.Clear(data);
        bool seen = false;
        for (int j = 0; j < Nodes; j++)
            for (int i = 0; i < Nodes; i++)
            {
                int m = (j + Soft) * Wide + i + Soft, at = (j * Nodes + i) * 2;
                float all = 0, low = 0, h = 0;
                for (int b = -Soft; b <= Soft; b++)
                    for (int a = -Soft; a <= Soft; a++)
                    {
                        int n = m + b * Wide + a;
                        if (away[n] >= Edge) continue;
                        float k = Far[a + Soft] * Far[b + Soft];
                        all += k; low += k * foot[n];
                    }
                if (all == 0) { data[at + 1] = short.MinValue; continue; }
                for (int b = -1; b <= 1; b++) for (int a = -1; a <= 1; a++) h += Near[a + 1] * Near[b + 1] * tall[m + b * Wide + a];
                data[at] = (short)MathF.Round(h * 100f);
                data[at + 1] = (short)Math.Clamp(MathF.Round((low / all - road) * 100f), short.MinValue + 1, short.MaxValue);
                seen |= data[at] > 4;
            }
        if (!seen) return null;
        return FormattableString.Invariant($"{road:F2} ") + Convert.ToBase64String(MemoryMarshal.AsBytes(data.AsSpan()));
    }

    // Only the sides of things are in the files: an island is a wall all round with nothing in it. What has something solid within
    // 1.25 m on both sides is filled. No truck fits in there, and no lane is that narrow.
    private static void Fill(float[] away, float[] top, float[] foot)
    {
        var was = work5 ??= new float[Wide * Wide];
        away.CopyTo(was, 0);
        foreach (var (dx, dz, far) in new[] { (1, 0, 3), (0, 1, 3), (1, 1, 2), (1, -1, 2) })
            for (int j = 0; j < Wide; j++)
                for (int i = 0; i < Wide; i++)
                {
                    int n = j * Wide + i;
                    if (was[n] <= Core) continue;
                    int a = Look(i, j, dx, dz, far), b = Look(i, j, -dx, -dz, far);
                    if (a < 0 || b < 0) continue;
                    float hi = (top[a] + top[b]) / 2, lo = MathF.Min(foot[a], foot[b]);
                    (top[n], foot[n]) = away[n] <= Core ? (MathF.Max(top[n], hi), MathF.Min(foot[n], lo)) : (hi, lo);
                    away[n] = 0;
                }
        int Look(int i, int j, int dx, int dz, int far)
        {
            for (int k = 1; k <= far; k++)
            {
                int x = i + k * dx, z = j + k * dz;
                if (x < 0 || z < 0 || x >= Wide || z >= Wide) return -1;
                if (was[z * Wide + x] <= Core) return z * Wide + x;
            }
            return -1;
        }
    }

    // The height of the road at the point of it that is nearest.
    private static float Road(IReadOnlyList<Vector3> ground, Vector2 at)
    {
        float best = float.MaxValue, y = 0;
        for (int i = 0; i < ground.Count; i++)
        {
            float dx = ground[i].X - at.X, dz = ground[i].Z - at.Y, d = dx * dx + dz * dz;
            if (d < best) (best, y) = (d, ground[i].Y);
        }
        return y;
    }

    private static float[] Kernel(int reach, float sigma)
    {
        var k = Enumerable.Range(-reach, 2 * reach + 1).Select(i => MathF.Exp(-i * i / (2 * sigma * sigma))).ToArray();
        float sum = k.Sum();
        return k.Select(v => v / sum).ToArray();
    }
}
