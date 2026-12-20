namespace CrossTraffic;

/// <summary>
///  Brings you gently up to a closed barrier, presses Enter until it starts to lift, and lets
///  go once it is up. An open one it only slows you for. Gate states as the game gives them: 0 closing, 1 closed, 2 opening, 3 open.
/// </summary>
public class Toll
{
    private const float Short = 5f;         // stops this far before the barrier: close enough to pay, as you found
    private const float Gentle = 0.9f;      // m/s² the approach is planned around
    private const float Late = 1.8f;        // m/s², an open one only needs a short brake near it
    private const float Walk = 5f;          // m/s, the fastest it will drive you up itself
    private const float Through = 8.3f;     // m/s (30 km/h), the fastest it lets you pass an open one

    private const float Step_ = 1.5f;       // m: inch forward this much when Enter did nothing
    public const float Farthest = -2.5f;    // m past where the game puts the barrier: your trigger was at +2 m
    private const double Wait = 2.5;        // s after pressing before inching closer

    private double pressedAt = -10, mutedUntil, seenAt = -10, stoppedAt = -1;
    private float stopAt = Short;           // where it stops now: moves up while the barrier stays down

    /// <summary>Where it means to stop, metres before the barrier (below 0: past it).</summary>
    public float StopAt => stopAt;

    /// <summary>False near your destination: its barrier is a company gate, not a toll. No creeping up to it.</summary>
    public bool Inch { get; set; } = true;
    private float last;                     // pedal last asked for
    private bool counted;                   // it has been counting down while opening
    private bool engaged;                   // it has the pedals until the barrier is up

    /// <param name="distance">Metres from your front bumper to the barrier, null if none.</param>
    /// <param name="queued">A vehicle is just ahead, so no rolling forward.</param>
    /// <returns>Pedal: above 0 brakes, below 0 is throttle. And whether to press Enter now.</returns>
    public (float Pedal, bool Press) Step(double now, float? distance, int state, float remaining, float speed,
                                          bool allowed, bool throttle, bool queued = false)
    {
        if (distance is not float away || !allowed)
        {
            // A barrier can drop out of the game's list for a moment.
            if (allowed && now - seenAt < 0.5) return (last, false);
            counted = engaged = false;
            stopAt = Short;
            return (last = 0f, false);
        }
        seenAt = now;

        if (state == 2 && remaining > 0.5f) counted = true;
        else if (state is 0 or 1) counted = false;
        bool up = state == 3 || state == 2 && counted && remaining <= 0.3f;
        if (throttle) mutedUntil = now + 1.5; // while you press, and a moment after (12 Dec 12:11: 8 s after a release it drove into a barrier)
        if (now < mutedUntil || away < Farthest - 1f)
        {
            engaged = false;
            stopAt = Short;
            return (last = 0f, false);
        }
        if (up)
        {
            // Only ever the brake, and only down to a sensible pace through it.
            engaged = false;
            stopAt = Short;
            float most = MathF.Sqrt(Through * Through + 2f * Late * MathF.Max(away - Short, 0f));
            return (last = speed > most + 0.5f ? Math.Clamp(0.1f + (speed - most) * 0.08f, 0.05f, 0.45f) : 0f, false);
        }

        float room = away - stopAt;
        float limit = MathF.Sqrt(2f * Gentle * MathF.Max(room - 2f, 0f)); // the pedal lags, so aim short
        // Until you are quicker than a gentle stop allows, or close, cruise control drives.
        if (speed > limit + 0.5f || room < 15f) engaged = true;

        float pedal = 0f;
        if (engaged)
        {
            float target = MathF.Max(limit, 1.5f);
            if (room <= 1f) pedal = speed > 1f ? 0.4f : 0.2f;
            // Found late at speed, brake only as hard as the room left needs, not a stab at 0.6.
            else if (speed > target + 0.3f)
                pedal = Math.Clamp(0.1f + (speed - target) * 0.1f, 0.05f, MathF.Max(0.25f, MathF.Min(0.6f, speed * speed / (2f * MathF.Max(room - 2f, 1f)) / 6f)));
            else if (queued) pedal = speed > 0.3f ? 0.25f : 0.15f;
            else if (speed < MathF.Min(target, Walk) - 0.8f)
                pedal = -Math.Clamp((MathF.Min(target, Walk) - speed) * 0.08f, 0.08f, 0.3f);
            else pedal = 0.01f; // coasting, with cruise control held off
        }

        // Closed (1): the countdown sits at 3.0 s and never runs, so press anyway (no press ever went out
        // before 11 Dec). Closing (0): wait until it is down. Lifting or open: leave it, a toggle could undo it.
        bool down = state == 1 || (state == 0 && remaining <= 0.05f);
        bool there = speed < 0.5f && room <= 1.2f;
        if (!there) stoppedAt = -1;
        else if (stoppedAt < 0) stoppedAt = now;
        bool press = down && there && now - pressedAt >= 2;
        if (press) pressedAt = now;
        // Pressed and waited, still down: the spot that takes Enter may be further on. Inch up to it,
        // a step at a time, as far as 2.5 m past where the game says the barrier is.
        if (down && there && !queued && stoppedAt >= 0 && now - stoppedAt > Wait && pressedAt >= stoppedAt && stopAt > Farthest && Inch)
        {
            stopAt = MathF.Max(stopAt - Step_, Farthest);
            stoppedAt = -1;
        }
        return (last = pedal, press);
    }
}
