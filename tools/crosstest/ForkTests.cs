using System.Numerics;
using CrossTraffic;

static class ForkTests
{
    public static void Run(Action<string, bool> check)
    {
        // North is -z. Road to a fork at z = -50: straight on, or a branch bending right (+x).
        var road = Enumerable.Range(0, 11).Select(i => new Vector3(0, 0, -5f * i)).ToArray();
        var ahead = Enumerable.Range(0, 11).Select(i => new Vector3(0, 0, -50 - 5f * i)).ToArray();
        var right = Enumerable.Range(0, 11).Select(i => new Vector3(0.12f * i * i, 0, -50 - 4.5f * i)).ToArray();
        var lanes = new List<Vector3[]> { road, ahead, right };
        var fwd = new Vector3(0, 0, -1);
        var none = LanePath.Follow(lanes, new Vector3(0, 0, -2), fwd, 100f)!;
        var withRight = LanePath.Follow(lanes, new Vector3(0, 0, -2), fwd, 100f, prefer: 1)!;
        check($"fork: no indicator: straight on (ends x {none.Points[^1].X:F1})", MathF.Abs(none.Points[^1].X) < 0.5f);
        check($"fork: indicator right: takes the right branch (ends x {withRight.Points[^1].X:F1})", withRight.Points[^1].X > 5f);
        var withLeft = LanePath.Follow(lanes, new Vector3(0, 0, -2), fwd, 100f, prefer: -1)!;
        check($"fork: indicator left, no left branch: straight on ({withLeft.Points[^1].X:F1})", MathF.Abs(withLeft.Points[^1].X) < 0.5f);

        // The GPS decides at a fork, over a stale indicator.
        var gpsRight = new List<Vector3> { new(0, 0, 0), new(0, 0, -50), new(12, 0, -95) };
        var gpsAhead = new List<Vector3> { new(0, 0, 0), new(0, 0, -50), new(0, 0, -100) };
        var g1 = LanePath.Follow(lanes, new Vector3(0, 0, -2), fwd, 100f, gps: gpsRight)!;
        check($"gps: route turns right, no indicator: right branch ({g1.Points[^1].X:F1})", g1.Points[^1].X > 5f);
        var g2 = LanePath.Follow(lanes, new Vector3(0, 0, -2), fwd, 100f, prefer: 1, gps: gpsAhead)!;
        check($"gps: route straight, indicator stuck right: straight on ({g2.Points[^1].X:F1})", MathF.Abs(g2.Points[^1].X) < 0.5f);

        // Route gone, indicator right, a lane 3.5 m to the right: moves over within the distance given.
        var own = Enumerable.Range(0, 21).Select(i => new Vector3(0, 0, -5f * i)).ToArray();
        var beside = Enumerable.Range(0, 21).Select(i => new Vector3(3.5f, 0, -5f * i)).ToArray();
        var two = new List<Vector3[]> { own, beside };
        var c = LanePath.Follow(two, new Vector3(0, 0, -1), fwd, 80f, change: 1, over: 10f)!;
        float at5 = c.Points.First(p => p.Z <= -6f).X, at12 = c.Points.First(p => p.Z <= -13f).X;
        check($"change: starts in your lane ({c.Points[0].X:F1})", MathF.Abs(c.Points[0].X) < 0.3f);
        check($"change: part way after 5 m ({at5:F1}), in the next lane after 12 m ({at12:F1})", at5 is > 0.5f and < 3f && at12 > 3.3f);
        var none2 = LanePath.Follow(two, new Vector3(0, 0, -1), fwd, 80f, change: -1, over: 10f)!;
        check($"change: no lane on that side: stays ({none2.Points[^1].X:F1})", MathF.Abs(none2.Points[^1].X) < 0.3f);
        var gpsLeft = new List<Vector3> { new(0, 0, 0), new(0, 0, -100) };
        var stay = LanePath.Follow(two, new Vector3(0, 0, -1), fwd, 80f, change: 1, over: 10f, gps: gpsLeft)!;
        check($"change: GPS stays in your lane: no move ({stay.Points[^1].X:F1})", MathF.Abs(stay.Points[^1].X) < 0.3f);

        // A point at a wrong height is laid on the road.
        var bump = road.ToArray(); bump[6] = new Vector3(0, 40, -30);
        var flat = LanePath.Follow(new List<Vector3[]> { bump }, new Vector3(0, 0, -2), fwd, 100f)!;
        check($"lane: a point 40 m up is put back on the road ({flat.Points.Max(p => p.Y):F1})", flat.Points.Max(p => p.Y) < 1f);
    }
}
