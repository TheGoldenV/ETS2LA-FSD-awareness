using System.Numerics;
using TruckLib.ScsMap;

namespace Autonomy;

/// <summary>One lane the game's own traffic takes through a place built by hand: a border post, a yard, a port.</summary>
/// <param name="Points">In its direction, about a metre apart, on the ground.</param>
/// <param name="Rare">The map marks it as one that few take.</param>
/// <param name="Trucks">It is there for trucks: at a border post the cars have others.</param>
public sealed record RealWay(ulong Uid, Vector3[] Points, bool Rare, bool Trucks = false)
{
    public Vector2 Min { get; } = new(Points.Min(p => p.X), Points.Min(p => p.Z));
    public Vector2 Max { get; } = new(Points.Max(p => p.X), Points.Max(p => p.Z));

    // Who may drive there, as the game's files call it. What is not known here is for somebody else.
    private static readonly HashSet<string> Ours = new() { "", "_tj_default", "trucks_only", "tr_bus_only" };

    /// <summary>Null for a parking place, one with no length, or one for others: buses, cars, escorts.</summary>
    public static RealWay? Read(Trajectory t)
    {
        string access = t.AccessRule.ToString();
        if (t.ParkingSpot || t.Nodes.Count < 2 || !Ours.Contains(access)) return null;
        var points = new List<Vector3>();
        for (int n = 0; n + 1 < t.Nodes.Count; n++)
        {
            Vector3 a = t.Nodes[n].Position, b = t.Nodes[n + 1].Position;
            float length = Vector3.Distance(a, b);
            if (length < 0.1f || length > 2000f) continue;
            Vector3 ta = Vector3.Transform(-Vector3.UnitZ, t.Nodes[n].Rotation) * length, tb = Vector3.Transform(-Vector3.UnitZ, t.Nodes[n + 1].Rotation) * length;
            int steps = Math.Max(2, (int)MathF.Ceiling(length));
            for (int i = points.Count == 0 ? 0 : 1; i <= steps; i++)
            {
                float w = i / (float)steps, w2 = w * w, w3 = w2 * w;
                points.Add((2 * w3 - 3 * w2 + 1) * a + (w3 - 2 * w2 + w) * ta + (3 * w2 - 2 * w3) * b + (w3 - w2) * tb);
            }
        }
        return points.Count < 5 ? null : new RealWay(t.Uid, points.ToArray(), t.LowProbability, access.StartsWith("tr"));
    }
}

/// <param name="From">First route point that is replaced.</param>
/// <param name="To">Last route point that is replaced.</param>
/// <param name="Line">What comes in its place, from route point From to To, about a metre apart.</param>
/// <param name="Aside">Furthest from the route, m.</param>
public sealed record WaySwap(int From, int To, Vector3[] Line, float Aside, ulong[] Through);

/// <summary>
///  Border posts and such are built by hand. The roads there are only drawn for the map and the GPS: at the one of 23 Dec 07:28
///  they run straight through the island with the booths. Pathfinding follows those. The lanes that traffic really takes lie
///  beside them, in the same map files. Where the route goes through something solid and such a lane goes past it, that is the way.
/// </summary>
public static class WayFinder
{
    private const float Aside = 6.5f;            // m from the route at which a lane may leave it and come back
    private const float Turned = 0.8f;           // cosine: 37 degrees
    private const float Sharpest = 1f / 9f;
    private const float Body = 1.15f;            // half a truck, without the mirrors and the few cm the scan is off

    /// <summary>The stretch of the route that runs through something solid, as route points. Null: none.</summary>
    /// <param name="solid">Is something solid in this box, for a truck standing at this height.</param>
    /// <param name="apart">What follows within this many metres belongs to it.</param>
    public static (int First, int Last)? Blocked(IReadOnlyList<Vector3> route, Func<Box, float, bool> solid, float apart = 60f)
    {
        int first = -1, last = -1, run = 0;
        for (int i = 0; i + 1 < route.Count; i++)
        {
            if (first >= 0 && Far(route, last, i) > apart) break;
            // Once near the middle is enough: a wall across the lane is thin. One post at the edge is for the tight spot planner.
            bool middle = Hit(route, i, solid, 0.7f);
            run = middle || Hit(route, i, solid) ? run + 1 : 0;
            if (run < 2 && !middle) continue;
            if (first < 0) first = Math.Max(0, i - (run > 1 ? 1 : 0));
            last = i;
        }
        return first < 0 ? null : (first, last);
    }

    /// <param name="route">The planned line, about 2 m apart.</param>
    /// <param name="truck">Where on it the truck is, as a route point: nothing behind it changes.</param>
    /// <param name="at">Where it is in the world.</param>
    /// <param name="taken">Something stands in it.</param>
    /// <param name="join">Metres it takes to get over to it, for each metre aside. Less is for walking pace.</param>
    public static WaySwap? Find(IReadOnlyList<Vector3> route, int truck, Vector3 at, IReadOnlyList<RealWay> ways, Func<Box, float, bool> solid, Func<Vector3, bool>? taken = null, float join = 12f)
    {
        // Rather past the next one as well, than back on the road just before it.
        if (Blocked(route, solid) is not var (first, last) || last <= truck) return null;
        var far = Blocked(route, solid, 130f)!.Value;
        return (far.Last > last ? Best(route, first, far.Last, truck, at, ways, solid, taken, join) : null) ?? Best(route, first, last, truck, at, ways, solid, taken, join);
    }

    private static WaySwap? Best(IReadOnlyList<Vector3> route, int first, int last, int truck, Vector3 at, IReadOnlyList<RealWay> ways, Func<Box, float, bool> solid, Func<Vector3, bool>? taken, float join)
    {
        WaySwap? best = null;
        float least = float.MaxValue;
        foreach (var (points, uids, rare, trucks) in Chains(route, ways))
        {
            if (Join(route, points, first, last, truck, at, join) is not { } swap) continue;
            swap = swap with { Through = uids };
            float cost = swap.Aside + (rare ? 3f : 0f) - (trucks ? 4f : 0f) + (taken != null && swap.Line.Any(taken) ? 8f : 0f);
            if (cost >= least || !Open(swap.Line, solid) || Sharp(swap.Line)) continue;
            (best, least) = (swap, cost);
        }
        return best;
    }

    // Lanes near the route, and those that go on from the end of one into the next.
    private static IEnumerable<(List<Vector3> Points, ulong[] Uids, bool Rare, bool Trucks)> Chains(IReadOnlyList<Vector3> route, IReadOnlyList<RealWay> ways)
    {
        Vector2 min = new(route.Min(p => p.X) - 40f, route.Min(p => p.Z) - 40f), max = new(route.Max(p => p.X) + 40f, route.Max(p => p.Z) + 40f);
        var near = ways.Where(w => w.Max.X > min.X && w.Min.X < max.X && w.Max.Y > min.Y && w.Min.Y < max.Y).ToList();
        int given = 0;
        var open = new Stack<List<RealWay>>(near.Select(w => new List<RealWay> { w }));
        while (open.Count > 0 && given < 400)
        {
            var chain = open.Pop();
            given++;
            yield return (chain.SelectMany((w, i) => i == 0 ? w.Points : w.Points.Skip(1)).ToList(), chain.Select(w => w.Uid).ToArray(), chain.Any(w => w.Rare), chain.Any(w => w.Trucks));
            if (chain.Count >= 4) continue;
            var end = chain[^1].Points;
            foreach (var next in near)
                if (!chain.Contains(next) && Vector3.Distance(end[^1], next.Points[0]) < 1.5f && Vector2.Dot(Way(end, end.Length - 1), Way(next.Points, 0)) > 0.86f)
                    open.Push(new List<RealWay>(chain) { next });
        }
    }

    private static WaySwap? Join(IReadOnlyList<Vector3> route, List<Vector3> lane, int first, int last, int truck, Vector3 at, float join)
    {
        // Where the lane is beside the route: before what is in the way, and after it.
        // Close to it and going the same way, so that nobody has to swerve.
        (int R, int L, float Away)? leave = null, back = null;
        float leaveCost = float.MaxValue, backCost = float.MaxValue;
        for (int i = Math.Max(0, join < 12f ? truck : 0); i < route.Count; i++)
        {
            if (i >= first && i <= last) continue;
            if (Beside(route, i, lane) is not var (l, away)) continue;
            float cost = away + 12f * MathF.Acos(Math.Clamp(Vector2.Dot(Way(lane, l, 4), Way(route, i, 2)), -1f, 1f)) + 0.03f * (i < first ? Far(route, i, first) : Far(route, last, i));
            if (i < first)
            {
                if (cost < leaveCost) (leave, leaveCost) = ((i, l, away), cost);
            }
            else if (leave != null && l > leave.Value.L + 3 && cost < backCost) (back, backCost) = ((i, l, away), cost);
        }
        if (leave is not { } a || back is not { } b || b.L <= a.L) return null;

        // From one to the other over a stretch in which a truck can do it: 12 m for each metre aside, less only where the lane
        // has just begun. It starts halfway before the last place where they are close.
        float need = MathF.Max(MathF.Min(join, 8f) + 4f, a.Away * join), needBack = MathF.Max(12f, b.Away * 12f);
        for (int i = a.R - 1; i >= 0 && Far(route, i, a.R) < need / 2f && Beside(route, i, lane) is var (l, away) && l < a.L; i--) a = (i, l, away);
        for (int i = b.R + 1; i < route.Count && Far(route, b.R, i) < needBack / 2f && Beside(route, i, lane) is var (l, away) && l > b.L; i++) b = (i, l, away);
        var line = lane.GetRange(a.L, b.L - a.L + 1);
        Vector3 start = route[a.R] - line[0], end = route[b.R] - line[^1];
        float whole = Far(line, 0, line.Count - 1), s = 0f;
        if (whole < 10f) return null;
        need = MathF.Min(need, whole * 0.6f);
        needBack = MathF.Min(needBack, whole * 0.6f);
        for (int i = 0; i < line.Count; i++)
        {
            Vector3 was = line[i];
            line[i] += start * Ease(s / need) + end * Ease((whole - s) / needBack);
            if (i + 1 < line.Count) s += Vector3.Distance(was, line[i + 1]);
        }
        line = Even(line);

        // Never sideways under the truck.
        Vector2 here = new(at.X, at.Z);
        float off = line.Min(p => Vector2.Distance(new(p.X, p.Z), here)), now = Vector2.Distance(new(route[truck].X, route[truck].Z), here);
        if (a.R <= truck && off > MathF.Max(1.2f, now + 0.2f)) return null;
        float most = line.Max(p => route.Min(r => Vector2.Distance(new(r.X, r.Z), new(p.X, p.Z))));
        return new WaySwap(a.R, b.R, line.ToArray(), most, Array.Empty<ulong>());
    }

    // 1 at 0, 0 from 1 on.
    private static float Ease(float t) { t = Math.Clamp(t, 0f, 1f); return 1f - t * t * (3f - 2f * t); }

    private static (int At, float Away)? Beside(IReadOnlyList<Vector3> route, int i, List<Vector3> lane)
    {
        int at = -1;
        float best = Aside;
        for (int k = 0; k < lane.Count; k++)
        {
            float d = Vector2.Distance(new(lane[k].X, lane[k].Z), new(route[i].X, route[i].Z));
            if (d < best) (best, at) = (d, k);
        }
        return at < 0 || MathF.Abs(lane[at].Y - route[i].Y) > 2.5f || Vector2.Dot(Way(lane, at), Way(route, i)) < Turned ? null : (at, best);
    }

    // About a metre between points, none doubled.
    private static List<Vector3> Even(List<Vector3> line)
    {
        var even = new List<Vector3> { line[0] };
        float left = 1f;
        for (int i = 1; i < line.Count; i++)
        {
            Vector3 a = line[i - 1], b = line[i];
            float length = Vector3.Distance(a, b);
            while (length > 0f && left <= length) { even.Add(Vector3.Lerp(a, b, left / length)); left += 1f; }
            left -= length;
        }
        if (Vector3.Distance(even[^1], line[^1]) > 0.3f) even.Add(line[^1]); else even[^1] = line[^1];
        // The corners where two pieces meet.
        for (int pass = 0; pass < 3; pass++)
        {
            var was = even.ToArray();
            for (int i = 1; i + 1 < even.Count; i++) even[i] = (was[i - 1] + 2f * was[i] + was[i + 1]) / 4f;
        }
        return even;
    }

    private static bool Open(Vector3[] line, Func<Box, float, bool> solid)
    {
        for (int i = 0; i + 1 < line.Length; i++) if (Hit(line, i, solid)) return false;
        return true;
    }

    private static bool Sharp(Vector3[] line)
    {
        for (int i = 4; i + 4 < line.Length; i += 2)
        {
            Vector2 a = Way(line, i - 4, 4), b = Way(line, i, 4);
            if (MathF.Abs(MathF.Atan2(a.X * b.Y - a.Y * b.X, Vector2.Dot(a, b))) / 4f > Sharpest) return true;
        }
        return false;
    }

    private static bool Hit(IReadOnlyList<Vector3> line, int i, Func<Box, float, bool> solid, float half = Body) =>
        solid(new Box(new Vector2(line[i].X, line[i].Z), Way(line, i), 1.2f, half), line[i].Y);

    private static Vector2 Way(IReadOnlyList<Vector3> line, int i, int over = 1)
    {
        int a = Math.Max(0, Math.Min(i, line.Count - 1 - over)), b = Math.Min(line.Count - 1, a + over);
        var d = new Vector2(line[b].X - line[a].X, line[b].Z - line[a].Z);
        return d.LengthSquared() < 1e-6f ? Vector2.UnitX : Vector2.Normalize(d);
    }

    private static float Far(IReadOnlyList<Vector3> line, int a, int b)
    {
        float s = 0f;
        for (int i = a; i < b; i++) s += Vector3.Distance(line[i], line[i + 1]);
        return s;
    }
}
