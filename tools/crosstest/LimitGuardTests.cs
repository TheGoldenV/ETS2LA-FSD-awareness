using CrossTraffic;

static class LimitGuardTests
{
    public static void Run(Action<string, bool> check)
    {
        const float K = 1 / 3.6f;
        // 110 limit with +20 % and +20 km/h: ETS2LA sets 152, rounded 150.
        var g = new LimitGuard();
        check("limit: normal road, nothing", g.Step(0, 110 * K, 150 * K, 152 * K) == null);
        g.Step(0.1, 110 * K, 150 * K, 152 * K);
        var put = g.Step(0.2, 0, 20 * K, 20 * K);
        check("limit gone, dropped to 20: puts 150 back", put is { } p && MathF.Abs(p.Desired - 150 * K) < 0.01f && MathF.Abs(p.Last - 152 * K) < 0.01f);
        check("limit: not again within 2 s", g.Step(0.3, 0, 20 * K, 20 * K) == null);
        // Its handler runs a moment after the limit goes.
        var h = new LimitGuard();
        h.Step(0, 90 * K, 120 * K, 128 * K);
        check("limit: no change yet", h.Step(0.1, 0, 120 * K, 128 * K) == null);
        check("limit: drop a tick later still caught", h.Step(0.2, 0, 20 * K, 20 * K) is { } q && MathF.Abs(q.Desired - 120 * K) < 0.01f);
        // You lower it yourself later on an unlimited road: left alone.
        var u = new LimitGuard();
        u.Step(0, 90 * K, 120 * K, 128 * K); u.Step(0.1, 0, 120 * K, 128 * K);
        check("limit: your own change later is yours", u.Step(10, 0, 100 * K, 128 * K) == null);
        // Cruise off: nothing.
        var o = new LimitGuard();
        o.Step(0, 90 * K, 0, 128 * K);
        check("limit: cruise off, nothing", o.Step(0.1, 0, 20 * K, 20 * K) == null);
        // A lower limit is the rules, not this.
        var l = new LimitGuard();
        l.Step(0, 90 * K, 120 * K, 128 * K);
        check("limit: a real lower limit is left", l.Step(0.1, 50 * K, 80 * K, 80 * K) == null);
    }
}
