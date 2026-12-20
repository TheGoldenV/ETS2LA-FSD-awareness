namespace CrossTraffic;

/// <summary>
///  ETS2LA sets your cruise speed from the speed limit plus your offsets. When the game reports
///  no limit (0: no sign, an unlimited autobahn, or facing the wrong way after a spin) it adds
///  the offsets to 0 before checking for 0, so a +20 km/h offset sets you to 20 km/h and its own
///  fallback speed never comes into it. This puts back the speed you had, and ETS2LA's record of
///  the last limit with it, so its sums stay right once a limit shows up again.
/// </summary>
public class LimitGuard
{
    private const double Watch = 3;          // seconds after the limit vanishes that a drop is its doing
    private const float OffsetOnly = 6.6f;   // m/s: ETS2LA's sum with no limit (your +20 km/h); any time below this is its doing
    private (float Desired, float Last)? before;
    private double lostAt = -100, putAt = -100;
    private float lastLimit = -1;

    /// <param name="limit">The game's speed limit, m/s; 0 when it has none.</param>
    /// <param name="desired">ETS2LA's cruise speed, m/s; 0 when cruise is off.</param>
    /// <param name="last">ETS2LA's own record of the limit it last applied, offsets included.</param>
    /// <returns>Values to put back, or null to leave it alone.</returns>
    public (float Desired, float Last)? Step(double now, float limit, float desired, float last)
    {
        bool known = limit > 0.5f;
        if (lastLimit > 0.5f && !known) lostAt = now;
        lastLimit = limit;

        if (known)
        {
            before = desired > 0.5f ? (desired, last) : null;
            return null;
        }
        // Only the drop that comes with the limit vanishing: later on you may set what you like.
        // In the wrong lane the game says -1, then 0, then -1: each change sets you to 20 km/h again
        // (19:08 on 11 Dec). So keep what you had for as long as there is no limit.
        if (before is not { } was || desired < 0.5f) return null;
        if (desired >= was.Desired - 0.5f) return null;
        if (now - lostAt > Watch && desired > OffsetOnly) return null; // you changed it yourself
        if (now - putAt < 2) return null; // not every tick: no fighting ETS2LA, no flood of diary lines
        putAt = now;
        return was;
    }
}
