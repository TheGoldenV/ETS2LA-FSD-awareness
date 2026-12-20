namespace CrossTraffic;

/// <summary>
///  Learns, from what ETS2LA's lane assist sends and how the truck then turns, how much the
///  truck curves per unit of steering sent. Sign included: nothing is assumed, so until it has
///  watched lane assist steer through a few bends it knows nothing and the fallback stays off.
/// </summary>
public class SteerLearner
{
    public const double Lag = 0.6;          // seconds from sending to the truck turning
    private const double Keep = 0.998;      // per sample: about the last 1000 samples count
    private const float Enough = 0.02f;     // sum of squared steering before it trusts itself

    // Lane assist sends on its own thread.
    private readonly object gate = new();
    private readonly Queue<(double T, float S)> sent = new();
    private double sxy, sxx;
    private float? trusted;                 // last good answer, kept through long straights

    public void Sent(double now, float steer)
    {
        lock (gate)
        {
            sent.Enqueue((now, steer));
            while (sent.Count > 0 && now - sent.Peek().T > 3) sent.Dequeue();
        }
    }

    /// <param name="curvature">1/m, right positive: turn rate over speed.</param>
    public void Seen(double now, float curvature, float speed)
    {
        if (speed < 8f) return;
        // What was sent a lag ago.
        (double T, float S)? then = null;
        lock (gate)
            foreach (var x in sent)
                if (MathF.Abs((float)(now - Lag - x.T)) < 0.15f) then = x;
        if (then is not { } s || MathF.Abs(s.S) is < 0.01f or > 0.6f) return;
        // Learn the answer at walking pace: the truck steers softer the faster it goes.
        float u = s.S * Soft(speed);
        sxy = sxy * Keep + u * curvature;
        sxx = sxx * Keep + u * u;
        if (sxx >= Enough && (float)(sxy / sxx) is var g && MathF.Abs(g) is > 0.06f and < 0.4f) trusted = g;
    }

    /// <summary>Curvature per unit of steering sent, or null until it is sure.</summary>
    /// <summary>How much softer the truck steers at speed: half as much at 150 km/h.</summary>
    public static float Soft(float speed) => 1f / (1f + (speed / 41.7f) * (speed / 41.7f));

    /// <summary>Curvature per unit of steering sent at this speed, or null until it is sure.</summary>
    public float? GainAt(float speed) => trusted * Soft(speed);
}

/// <summary>What the fallback sees this tick.</summary>
public readonly record struct KeepView(
    double Now, bool Allowed, bool LaneMode, bool Route, double SinceRoute, float Speed,
    float Offset,          // metres your front is right of the lane's middle
    float Heading,         // radians the lane turns right of where you point
    float RoadCurve,       // 1/m the lane bends just ahead, right positive
    float LaneLeft,        // metres of lane known ahead
    float Curvature,       // 1/m the truck is turning now, right positive
    float? Gain);

/// <summary>What to send: a steering value, or null to send nothing.</summary>
public readonly record struct KeepOut(float? Steer, string? Panel, string? Note);

/// <summary>
///  While Pathfinding has dropped the route, keeps the truck in the lane it is in by steering
///  along the map's lane line. Only on the way the truck was going, only for a few seconds of
///  missing route, and never through a junction it has no lines for. Ends by easing the wheel
///  back to straight and calling you.
/// </summary>
public class LaneKeep
{
    public const float MaxSteer = 0.25f, Rate = 0.5f;   // per second; the floor, see SteerLimit
    public const double Longest = 30;

    /// <summary>
    ///  Steering it may use. 15 Dec 20:24: route lost at 17 km/h in a small street, it steered 0.25 for a second (its whole
    ///  limit), could not make the bend, and gave up. About 5 m/s² sideways is allowed: more steering slowly, 0.25 from 50 km/h.
    /// </summary>
    public static float SteerLimit(float speed, float gain) =>
        Math.Clamp(5f / (MathF.Max(speed, 3f) * MathF.Max(speed, 3f) * MathF.Max(MathF.Abs(gain), 0.05f)), MaxSteer, 0.7f);

    /// <summary>How fast the wheel may move: twice as fast under 30 km/h, where bends come within metres.</summary>
    public static float RateAt(float speed) => speed < 30f / 3.6f ? 2f * Rate : Rate;
    private const float Settle = 0.7f, Damp = 3f;              // rad/s; 2 = critically damped
    public enum State { Off, On, Easing }
    public State Now { get; private set; }

    private double since, last;
    private float steer, wrongFor, help, smooth, closest;
    private string why = "";
    private bool spent;                  // stopped once: not again until the route is back
    private double spentAt;
    private int retries;                 // times it tried again after giving up, for this route loss

    /// <summary>Back to off, as at the start.</summary>
    public void Reset()
    {
        Now = State.Off;
        steer = wrongFor = help = 0f;
        spent = false;
        retries = 0;
        last = 0;
    }

    /// <summary>
    ///  Curvature wanted (1/m, right positive) to follow a line: its bend, back towards its
    ///  direction and its middle. Settles in about 4 s at any speed, critically damped, slow
    ///  enough for the truck's 0.7 s steering lag. Shared with the toll guide.
    /// </summary>
    /// <param name="offset">Metres right of the line.</param>
    /// <param name="heading">Radians the line points right of the truck.</param>
    /// <param name="help">Slow help where the truck answers softer than learned; kept by the caller.</param>
    public static float Law(float speed, float offset, float heading, float bend, ref float help, double dt)
    {
        speed = MathF.Max(speed, 8f);
        float a = (Settle / speed) * (Settle / speed), b = Damp * Settle / speed;
        help = Math.Clamp(help - 0.3f * a * offset * (float)dt, -0.003f, 0.003f);
        return bend - a * offset + b * heading + help;
    }

    public static float Lookahead(float speed) => Math.Clamp(2f * speed, 15f, 70f);

    /// <summary>Your indicator with the route gone: lane keep may take over again, to move you over.</summary>
    public void Rearm() { spent = false; toldWhy = false; }
    private bool toldWhy;

    public KeepOut Step(in KeepView v)
    {
        double dt = last > 0 ? Math.Clamp(v.Now - last, 0, 0.2) : 0.05;
        last = v.Now;
        switch (Now)
        {
            case State.Off:
            {
                if (v.Route) { spent = false; toldWhy = false; retries = 0; }
                // Gave up, route still gone, and the truck is back near the lane: try again, twice, instead of waiting for the route.
                else if (spent && retries < 2 && v.Now - spentAt > 4) { spent = false; retries++; }
                // Not after 10 s any more: a toll can take 30 s, and on 11 Dec the green line was shown but
                // never followed once the route had been gone that long.
                string? block = spent ? "it gave up earlier and waits for the route" : v.Route ? null : !v.Allowed ? "assists are off"
                    : !v.LaneMode ? "driving mode has no lane steering" : v.SinceRoute > 120 ? "route gone for over 2 minutes"
                    : v.Speed < 10f / 3.6f ? null : v.Gain == null ? "steering not learned yet (drive a while with lane assist)"
                    : MathF.Abs(v.Offset) > 2.5f ? $"{v.Offset:+0.0;-0.0} m off the lane's middle"
                    : MathF.Abs(v.Heading) > 35f * MathF.PI / 180f ? "pointing away from the lane"
                    : v.LaneLeft < 0.4f * Lookahead(v.Speed) ? $"only {v.LaneLeft:F0} m of lane known ahead (no lane under you?)" : null;
                if (block != null || v.Route || v.Speed < 10f / 3.6f)
                {
                    // Once per route loss, so the diary says why the green line is not being followed.
                    if (block != null && !v.Route && v.SinceRoute > 3 && v.Speed >= 10f / 3.6f && !toldWhy)
                    {
                        toldWhy = true;
                        return new KeepOut(null, null, $"Lane keep: not following the map lane: {block}");
                    }
                    return default;
                }
                Now = State.On;
                since = v.Now;
                steer = 0f;
                wrongFor = help = 0f;
                smooth = v.Curvature;
                closest = MathF.Abs(v.Offset);
                return Drive(v, dt, $"Lane keep: route gone at {v.Speed * 3.6f:F0} km/h, following the map lane " +
                                    $"(learned {v.Gain:F3} per unit, {v.Offset:+0.0;-0.0} m off)");
            }
            case State.On:
                if (v.Route) { Now = State.Off; return new KeepOut(null, null, "Lane keep: route back, lane assist steers again"); }
                if (!v.Allowed || !v.LaneMode)
                {
                    // You took over: let go of the wheel at once, never fight you.
                    Now = State.Off;
                    spent = true;
                    return new KeepOut(0f, null, "Lane keep: assists off, let go");
                }
                closest = MathF.Min(closest, MathF.Abs(v.Offset));
                string? stop = v.Now - since > Longest ? "route still gone"
                    : MathF.Abs(v.Offset) > 3f ? "drifting from the lane"
                    : v.LaneLeft < Lookahead(v.Speed) * 0.3f ? "no lane lines ahead (junction)"
                    : wrongFor > 1.2f || MathF.Abs(v.Offset) > closest + 2f ? "truck turning the wrong way"
                    : null;
                if (stop != null)
                {
                    Now = State.Easing;
                    spent = true;
                    spentAt = v.Now;
                    why = stop;
                    return Ease(v, dt, $"Lane keep: stopped, {stop}. Steer yourself");
                }
                return Drive(v, dt, null);
            case State.Easing:
                if (v.Route) { Now = State.Off; return new KeepOut(null, null, null); }
                if (!v.Allowed || !v.LaneMode) { Now = State.Off; return new KeepOut(0f, null, null); }
                return Ease(v, dt, null);
        }
        return default;
    }

    private KeepOut Drive(in KeepView v, double dt, string? note)
    {
        float gain = v.Gain!.Value;
        // Follow the road's own bend, turn towards the lane's direction and back to its middle.
        // All three come from the map, so they do not jitter. Tuned to settle in about 4 s at
        // any speed, critically damped, slow enough for the truck's 0.7 s steering lag.
        float want = Law(v.Speed, v.Offset, v.Heading, v.RoadCurve, ref help, dt);
        // Turning clearly the other way from what is asked: count it, and give up if it lasts.
        // Smoothed: the turn rate jitters by about 0.002 per metre on a straight.
        smooth += (v.Curvature - smooth) * (float)dt / 0.8f;
        if (MathF.Abs(want) > 0.001f && smooth * want < 0 && MathF.Abs(smooth) > MathF.Abs(want) * 0.3f + 0.0008f)
            wrongFor += (float)dt;
        else wrongFor = MathF.Max(0f, wrongFor - (float)dt);
        float limit = SteerLimit(v.Speed, gain);
        float target = Math.Clamp(want / gain, -limit, limit);
        float rate = RateAt(v.Speed);
        steer += Math.Clamp(target - steer, -rate * (float)dt, rate * (float)dt);
        return new KeepOut(steer, "LANE KEEP: following the map lane (no route)", note);
    }

    private KeepOut Ease(in KeepView v, double dt, string? note)
    {
        // Going wrong: let go quickly. Otherwise gently, the road may still bend.
        float rate = why is "truck turning the wrong way" or "drifting from the lane" ? 4 * Rate : Rate;
        steer += Math.Clamp(-steer, -rate * (float)dt, rate * (float)dt);
        if (MathF.Abs(steer) < 0.005f)
        {
            Now = State.Off;
            // One last 0 so the game does not keep the last value we sent.
            return new KeepOut(0f, $"STEER YOURSELF: {why}", note);
        }
        return new KeepOut(steer, $"STEER YOURSELF: {why}", note);
    }
}
