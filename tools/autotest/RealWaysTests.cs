using System.Numerics;
using Autonomy;

/// <summary>The lane that traffic takes in place of a road that is only drawn for the map: when it is taken, and when not.</summary>
public static class RealWaysTests
{
    private static Vector3[] Straight(float x, float from, float to, float step) => Enumerable.Range(0, (int)((to - from) / step) + 1).Select(i => new Vector3(x, 0, -(from + i * step))).ToArray();

    private static ObstacleField Island(float x0, float x1, float a0, float a1)
    {
        var all = new List<Column>();
        for (float a = a0; a <= a1; a += 0.08f) { all.Add(new(x0, -a, 0, 3)); all.Add(new(x1, -a, 0, 3)); }
        for (float x = x0; x <= x1; x += 0.08f) { all.Add(new(x, -a0, 0, 3)); all.Add(new(x, -a1, 0, 3)); }
        return new(all);
    }

    // Beside the route by so many metres between two places, and on it before and after.
    private static RealWay Lane(ulong uid, float aside, float from, float to, bool rare = false, bool trucks = false, float ease = 30f)
    {
        var p = Straight(0f, from, to, 1f);
        for (int i = 0; i < p.Length; i++)
        {
            float t = Math.Clamp(MathF.Min(i, p.Length - 1 - i) / ease, 0f, 1f);
            p[i].X = aside * t * t * (3 - 2 * t);
        }
        return new RealWay(uid, p, rare, trucks);
    }

    public static void Run(Action<string, bool> check)
    {
        var route = Straight(0f, 0f, 300f, 2f);
        var island = Island(-1.5f, 1.5f, 140f, 165f);
        Func<Box, float, bool> solid = (b, y) => island.Hits(b, y, 0f, 3.7f);
        WaySwap? Find(int truck, IReadOnlyList<RealWay> ways, Func<Vector3, bool>? taken = null, Vector3? at = null, float join = 12f) => WayFinder.Find(route, truck, at ?? route[truck], ways, solid, taken, join);
        float Least(WaySwap s) => s.Line.Min(p => { var (l, r) = island.Room(new Box(new(p.X, p.Z), new(0, -1), 0.5f, 1.15f), 0f, 9f); return MathF.Min(l, r); });
        float Step(WaySwap s) => Enumerable.Range(0, s.Line.Length - 1).Max(i => Vector3.Distance(s.Line[i], s.Line[i + 1]));

        check("the route through the island is seen as blocked", WayFinder.Blocked(route, solid) is var (a, b) && a is >= 67 and <= 71 && b is >= 80 and <= 84);
        check("a thin wall across the lane is seen", WayFinder.Blocked(route, (box, _) => new ObstacleField(Enumerable.Range(-40, 81).Select(i => new Column(i * 0.1f, -101f, 0, 3))).Hits(box, 0f, 0f, 3.7f)) != null);
        check("an open road is not", WayFinder.Blocked(route, (_, _) => false) == null);
        check("one post at the edge is not", WayFinder.Blocked(route, (box, _) => new ObstacleField(new[] { new Column(1.1f, -100f, 0, 3) }).Hits(box, 0f, 0f, 3.7f)) == null);

        var right = Lane(1, 5f, 80f, 230f);
        var s = Find(5, new[] { right });
        check($"takes the lane beside it ({(s == null ? "none" : $"{s.Aside:F1} m aside, {Least(s):F1} m of air, steps {Step(s):F1} m")})", s is { Aside: > 4f and < 6f } && Least(s) > 1f && Step(s) < 2.2f);
        check("joins the route without a step", s != null && Vector3.Distance(s.Line[0], route[s.From]) < 0.5f && Vector3.Distance(s.Line[^1], route[s.To]) < 0.5f);
        check("no lane there: none", Find(5, Array.Empty<RealWay>()) == null);
        check("a lane that goes through it too: none", Find(5, new[] { Lane(2, 0.5f, 80f, 230f) }) == null);
        check("a lane the other way: none", Find(5, new[] { new RealWay(3, right.Points.Reverse().ToArray(), false) }) == null);
        check("of two, not the one few take", Find(5, new[] { Lane(4, 5f, 80f, 230f, rare: true), Lane(5, -5.5f, 80f, 230f) })?.Through[0] == 5);
        check("of two, the one for trucks", Find(5, new[] { Lane(4, 5f, 80f, 230f), Lane(5, -5.5f, 80f, 230f, trucks: true) })?.Through[0] == 5);
        check("of two, not the one somebody stands in", Find(5, new[] { Lane(4, 5f, 80f, 230f), Lane(5, -5.5f, 80f, 230f) }, p => p.X > 3f)?.Through[0] == 5);
        check("two lanes that go on from each other", Find(5, new[] { new RealWay(6, right.Points[..70], false), new RealWay(7, right.Points[69..], false) })?.Through.Length == 2);
        check("already past the split: never sideways under the truck", Find(62, new[] { right }) is not { } late || Vector2.Distance(new(late.Line.MinBy(p => Vector3.Distance(p, route[62])).X, 0), default) < 1.3f);
        check("beyond it: none", Find(90, new[] { right }) == null);
        // At the island with a lane that begins right there: only for walking pace.
        var near = new[] { new RealWay(8, Straight(4.5f, 118f, 200f, 1f).Concat(Straight(4.5f, 201f, 201f, 1f)).ToArray(), false) };
        var slow = Find(58, near, join: 3.2f);
        check($"a lane 4.5 m beside it, joined in a few metres at walking pace ({(slow == null ? "none" : $"{Least(slow):F1} m of air")})", slow != null && Least(slow) > 0.3f);

        // The same lane on the way there, whatever place it is asked from: it must not wander.
        var asked = Enumerable.Range(5, 30).Select(i => Find(i, new[] { right })).ToList();
        check("the same way from everywhere before it", asked.All(q => q != null && q.From == asked[0]!.From && q.To == asked[0]!.To));
    }
}
