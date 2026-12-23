using System.Numerics;

namespace Autonomy;

/// <summary>
///  What moves and what holds the truck back, for each kilo of it: on a level road the acceleration is
///  throttle * Power / speed - Roll - Drag * speed². Off the throttle there is no engine brake in it: the recordings
///  show none.
/// </summary>
/// <param name="Power">W per kg at full throttle.</param>
/// <param name="Roll">m/s² lost to the tyres.</param>
/// <param name="Drag">m/s² lost to the air, for each (m/s)².</param>
public readonly record struct Forces(float Power, float Roll, float Drag)
{
    /// <summary>
    ///  Fitted to 864 seconds of the recordings of 22 Dec (no trailer): it explains the measured acceleration to 0.05 m/s²,
    ///  and hills came out at 1.01 times gravity. On 21 Dec the same fit gave 12 W/kg: three times as heavy.
    /// </summary>
    public static readonly Forces Measured = new(38.7f, 0.142f, 1.43e-4f);

    /// <summary>A first guess for a mass (kg), from an engine of 350 kW; TruckLearner does better after a few minutes.</summary>
    public static Forces For(float mass) => new(350000f / MathF.Max(mass, 5000f), Measured.Roll, 1.29f / MathF.Max(mass, 5000f));

    /// <summary>Acceleration (m/s²) at a throttle of 0 to 1 on a slope (metres up per metre).</summary>
    public float Acceleration(float speed, float slope, float throttle) =>
        throttle * MathF.Min(Power / MathF.Max(speed, 3f), 3f) - Roll - Drag * speed * speed - 9.81f * slope;
}

/// <summary>
///  Learns Forces while driving: a second at a time, from how the speed and the height changed at the throttle the truck had.
///  Seconds with the brake on, in a bend or with a moving pedal say nothing and are left out.
/// </summary>
public sealed class TruckLearner
{
    private const float Forget = 0.997f;                // a second counts half after about four minutes of useful ones
    private const float Slowest = 14f;                  // below 50 km/h it is the gears that limit the pull, not the power
    private readonly double[,] sums = new double[3, 3];
    private readonly double[] right = new double[3];
    private (double T, float V, float Y, float Throttle, Vector2 At)? from;
    private bool spoilt;
    private float metres;
    private Vector2 last;
    private float usual;                                // how far off its foretelling usually is, m/s²

    public Forces Now { get; private set; }
    /// <summary>Useful seconds so far.</summary>
    public int Seconds { get; private set; }

    public TruckLearner(Forces start) => Reset(start);

    /// <summary>Another load, another truck: start again.</summary>
    public void Reset(Forces start)
    {
        Array.Clear(sums);
        Array.Clear(right);
        Now = start;
        Seconds = 0;
        from = null;
        usual = 0.5f;
        // The guess counts as a few seconds' worth, so the first odd ones cannot run away with it.
        // In units that make all three about 1: power / 10, roll / 0.1, drag / 1e-4.
        for (int i = 0; i < 3; i++) { sums[i, i] = 0.03; }
        right[0] = 0.03 * start.Power / 10; right[1] = 0.03 * start.Roll / 0.1; right[2] = 0.03 * start.Drag / 1e-4;
    }

    /// <param name="at">Where the truck is, seen from above, and its height.</param>
    /// <param name="turn">Radians per second.</param>
    public void Watch(double now, float speed, Vector2 at, float height, float throttle, float brake, float turn)
    {
        if (from is not { } f || now - f.T > 1.6 || now < f.T) { Begin(); return; }
        metres += Vector2.Distance(at, last);
        last = at;
        if (brake > 0.005f || MathF.Abs(turn) > 0.05f || MathF.Abs(throttle - f.Throttle) > 0.1f || speed < Slowest) spoilt = true;
        double dt = now - f.T;
        if (dt < 1.0) return;
        float v = (speed + f.V) * 0.5f, slope = (height - f.Y) / MathF.Max(metres, 1f), acc = (float)((speed - f.V) / dt);
        float t = (throttle + f.Throttle) * 0.5f;
        bool sane = !spoilt && MathF.Abs(slope) < 0.12f && MathF.Abs(metres - v * (float)dt) < 0.15f * v + 1f
                    && MathF.Abs(acc - Now.Acceleration(v, slope, t)) < 1.2f && !(t > 0.02f && t < 0.05f);
        Begin();
        if (!sane) return;

        // Odd seconds (a gear change, a bump) count for little, measured by how well it usually does.
        float off = MathF.Abs(acc - Now.Acceleration(v, slope, t)), scale = MathF.Max(2f * usual, 0.08f);
        double w = 1 / (1 + off * off / (scale * scale));
        usual += (MathF.Min(off, 1f) - usual) * 0.05f;
        double[] x = { t * 10 / v, -0.1, -v * v * 1e-4 };
        double y = acc + 9.81f * slope;
        for (int i = 0; i < 3; i++)
        {
            right[i] = right[i] * Forget + w * x[i] * y;
            for (int j = 0; j < 3; j++) sums[i, j] = sums[i, j] * Forget + w * x[i] * x[j];
        }
        Seconds++;
        if (Solve() is { } s)
            Now = new((float)Math.Clamp(s[0] * 10, 4, 80), (float)Math.Clamp(s[1] * 0.1, 0.03, 0.3), (float)Math.Clamp(s[2] * 1e-4, 1e-5, 4e-4));

        void Begin()
        {
            from = (now, speed, height, throttle, at);
            last = at;
            metres = 0f;
            spoilt = brake > 0.005f || MathF.Abs(turn) > 0.05f;
        }
    }

    private double[]? Solve()
    {
        double D(double a, double b, double c, double d, double e, double f, double g, double h, double i) => a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        var m = sums;
        double det = D(m[0, 0], m[0, 1], m[0, 2], m[1, 0], m[1, 1], m[1, 2], m[2, 0], m[2, 1], m[2, 2]);
        if (Math.Abs(det) < 1e-12) return null;
        return new[]
        {
            D(right[0], m[0, 1], m[0, 2], right[1], m[1, 1], m[1, 2], right[2], m[2, 1], m[2, 2]) / det,
            D(m[0, 0], right[0], m[0, 2], m[1, 0], right[1], m[1, 2], m[2, 0], right[2], m[2, 2]) / det,
            D(m[0, 0], m[0, 1], right[0], m[1, 0], m[1, 1], right[1], m[2, 0], m[2, 1], right[2]) / det,
        };
    }
}

/// <summary>What predictive cruise wants.</summary>
/// <param name="Offset">
///  m/s to add to the set speed, within the allowance. It is what to aim for, not what the truck will do: a cruise control
///  that brakes only some way over its target lets the truck run past the allowance, so brake from set + Faster at the latest.
/// </param>
/// <param name="LiftOff">Its plan has no throttle in it for the next stretch: rolling.</param>
public readonly record struct CrestOut(float Offset, bool LiftOff, string Reason);

/// <summary>
///  Cruise control that knows the hills (as Volvo's I-See and the like): lifts off before a crest, lets the truck gain on the
///  way down instead of braking, gathers a little speed before a climb. It weighs work against time over the road it
///  can see, so that on the level the cheapest speed is exactly the set speed: it saves by when it pushes, not by
///  driving slower.
/// </summary>
public sealed class Crest
{
    private const float Cell = 25f, Grid = 0.5f / 3.6f;
    private const int Steps = 60, Under = 50;           // 1.5 km ahead; down to 25 km/h under the set speed, for climbs no truck can hold

    /// <summary>The most it takes off and adds (m/s).</summary>
    public float Slower { get; init; } = 8f / 3.6f;
    public float Faster { get; init; } = 4f / 3.6f;
    /// <summary>Over the speed limit it adds no more than this (m/s), whatever Faster says.</summary>
    public float OverLimit { get; init; } = 0f;

    private double plannedAt = double.MinValue, steppedAt = double.MinValue;
    private float wanted, given;
    private bool rolling;
    private string reason = "";

    /// <param name="road">The way ahead from the bumper with its heights. Beyond its end nothing is assumed.</param>
    /// <param name="set">The driver's set speed, m/s.</param>
    /// <param name="limit">The speed limit in m/s, 0 when there is none.</param>
    /// <param name="busy">Something else decides the speed now (traffic, a bend, a junction): no advice, and start afresh after it.</param>
    public CrestOut Step(double now, IReadOnlyList<Vector3> road, float speed, float set, float limit, in Forces truck, bool busy = false)
    {
        if (busy || set < 11f || speed < set - 25f / 3.6f || speed > set + 12f / 3.6f)
        {
            wanted = given = 0f;
            rolling = false;
            reason = "";
            plannedAt = double.MinValue;
            steppedAt = now;
            return default(CrestOut) with { Reason = "" };
        }
        if (now - plannedAt >= 1.0)
        {
            plannedAt = now;
            float most = limit > 0f ? Math.Clamp(limit + OverLimit - set, 0f, Faster) : Faster;
            (wanted, rolling, reason) = Plan(Slopes(road), speed, set, most, truck);
        }
        // Moves gently, whatever the plan does.
        float dt = (float)Math.Clamp(now - steppedAt, 0, 0.5);
        steppedAt = now;
        given += Math.Clamp(wanted - given, -0.5f * dt, 0.4f * dt);
        return new(given, rolling, reason);
    }

    // Metres up per metre for each step of the way, a little smoothed: a line's heights can come in steps.
    internal static float[] Slopes(IReadOnlyList<Vector3> road)
    {
        var heights = new List<float>();
        float at = 0f, next = 0f;
        for (int i = 0; i + 1 < road.Count && heights.Count <= Steps; i++)
        {
            Vector3 d = road[i + 1] - road[i];
            float len = new Vector2(d.X, d.Z).Length();
            if (len < 1e-3f) continue;
            for (; next <= at + len && heights.Count <= Steps; next += Cell) heights.Add(road[i].Y + d.Y * (next - at) / len);
            at += len;
        }
        var s = new float[Math.Max(0, heights.Count - 1)];
        for (int i = 0; i < s.Length; i++)
        {
            int a = Math.Max(0, i - 1), b = Math.Min(heights.Count - 1, i + 2);
            s[i] = Math.Clamp((heights[b] - heights[a]) / ((b - a) * Cell), -0.15f, 0.15f);
        }
        return s;
    }

    // The cheapest way over the road ahead, found backwards from its end: for every place and speed, the work still to do.
    private (float Offset, bool Rolling, string Reason) Plan(float[] slopes, float speed, float set, float most, in Forces truck)
    {
        if (slopes.Length < 12) return (0f, false, "");         // under 300 m says nothing about a hill
        int over = (int)MathF.Floor(most / Grid + 0.01f), levels = Under + over + 1, n = slopes.Length;
        float V(int level) => set + (level - Under) * Grid;
        // A second is worth this much work: just what makes the set speed the cheapest one on the level.
        float second = 2f * truck.Drag * set * set * set;
        var cost = new float[levels];
        var after = new float[levels];
        var best = new int[n, levels];
        for (int j = 0; j < levels; j++)
        {
            float v = V(j), under = MathF.Max(0f, set - v);
            after[j] = -0.5f * v * v + 0.25f * under * under;   // speed left at the end is work already done
        }
        float power = truck.Power * 0.95f;
        for (int i = n - 1; i >= 0; i--)
        {
            for (int j = 0; j < levels; j++)
            {
                float v = V(j), least = float.MaxValue;
                int pick = Math.Max(0, j - 1);
                if (v < 3f) { cost[j] = 1e9f; best[i, j] = j; continue; }
                for (int k = Math.Max(0, j - 12); k <= Math.Min(levels - 1, j + 8); k++)
                {
                    float u = V(k), mean = (v + u) * 0.5f, time = Cell / mean;
                    float push = (u * u - v * v) / (2f * Cell) + truck.Roll + truck.Drag * mean * mean + 9.81f * slopes[i];  // m/s² from the engine; below 0 the brake
                    if (push * mean > power && k > Math.Max(0, j - 12)) continue;   // more than the engine has
                    float c = after[k] + second * time + Cell * (push > 0f ? push : -0.3f * push);
                    float slow = set - Slower - u;
                    if (slow > 0f) c += slow * slow * 4f + slow;    // under the allowance only if the hill leaves no choice
                    if (c < least) (least, pick) = (c, k);
                }
                cost[j] = least;
                best[i, j] = pick;
            }
            (cost, after) = (after, cost);
        }

        int now = Math.Clamp((int)MathF.Round((speed - set) / Grid) + Under, 0, levels - 1), level = now;
        int look = Math.Clamp((int)MathF.Ceiling(speed * 2.5f / Cell), 1, n);   // cruise control follows a target, so aim a little ahead
        bool roll = true;
        float target = V(now);
        for (int i = 0; i < Math.Min(n, Math.Max(look, 4)); i++)
        {
            int to = best[i, level];
            float v = V(level), u = V(to), mean = (v + u) * 0.5f;
            if ((u * u - v * v) / (2f * Cell) + truck.Roll + truck.Drag * mean * mean + 9.81f * slopes[i] > 0.06f) roll = false;
            level = to;
            if (i < look) target = u;
        }
        float offset = Math.Clamp(target - set, -Slower, most);
        // Back at the set speed anyway, or hardly off it: leave cruise control alone.
        if (MathF.Abs(offset) < 1.2f / 3.6f) return (0f, false, "");
        return (offset, roll && offset < 0f, Why(slopes, offset, set, truck));
    }

    // Said in words that hold for a while: distances in steps, and nothing about a hill that is still far away.
    private static string Why(float[] slopes, float offset, float set, in Forces truck)
    {
        int up = Array.FindIndex(slopes, s => s > 0.015f), down = Array.FindIndex(slopes, s => s < -0.012f);
        float here = slopes[0];
        string In(int cells) => cells * Cell is var m && m < 50f ? "" : $" in {MathF.Round(m / 50f) * 50f:F0} m";
        if (offset > 0f)
            return here < -0.012f ? "letting it run: free speed from the hill" : up >= 0 ? $"climb{In(up)}: taking a run at it" : "";
        if (here < -0.012f) return "rolling: the hill brings the speed back";
        if (down >= 0 && down * Cell <= 400f) return here > 0.012f ? $"top of the hill{In(down)}: easing off, the way down does the rest" : $"downhill{In(down)}: rolling towards it";
        return here > 0.012f && truck.Acceleration(set, here, 1f) < 0f ? "steep climb: this is what the engine has" : here > 0.012f ? "climbing: a little slower costs little time" : "";
    }
}
