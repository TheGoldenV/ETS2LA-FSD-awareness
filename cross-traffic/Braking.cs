using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  Turns "you should wait" into brake pressure, and knows when to let go. ETS2LA already
///  slows for junctions, so this only has a say in the last few metres.
/// </summary>
public class Braking
{
    private const double HoldSeconds = 1.0;     // stays on this long after the way looks clear
    private const double HoldStopped = 2.5;     // once stopped at the line: 12 Dec 12:54 it let go after 1 s, nosed out, and braked again nine times in 12 s
    private const double GiveUpSeconds = 60.0;  // never sit there for ever
    private const double MutedSeconds = 10.0;
    private const float Furthest = 10f;         // to the stop line, just short of the crossing road
    private const float InchAfter = 20f;        // seconds waiting before it starts nosing out
    private const float Creep = 0.25f, MostCreep = 0.45f; // throttle, kept under what counts as yours
    private const float Fastest = 9f;           // m/s; faster than this there is no stopping in time
        private const float Easing = 0.15f;         // most the pedal grows in one step, doubled if close

    private double startedAt = -1, wantedAt = 0, mutedUntil = 0, stoppedAt = -1;
    private float pedal, power;

    public bool Active => startedAt >= 0;

    /// <summary>Seconds since it brought you to a stop, until you are properly moving again.</summary>
    public float Waited { get; private set; }

    /// <param name="distance">Metres from your front bumper to the line to stop at.</param>
    /// <param name="hold">Do not move forward now: something is just ahead or about to pass.</param>
    /// <returns>Brake 0 to 1, below zero for a touch of throttle, or null to leave the pedals alone.</returns>
    public float? Step(double now, bool wanted, float distance, float speed, bool allowed, bool throttle, bool hold = false)
    {
        if (Active && speed < 0.5f && stoppedAt < 0) stoppedAt = now;
        if (speed > 3f || !allowed) stoppedAt = -1;
        Waited = stoppedAt < 0 ? 0f : (float)(now - stoppedAt);

        if (!allowed) { startedAt = -1; return null; }

        if (Active && (throttle && now - startedAt > 0.5 || now - startedAt > GiveUpSeconds))
        {
            startedAt = -1;
            mutedUntil = now + MutedSeconds;
        }
        if (now < mutedUntil) return null;

        if (wanted) wantedAt = now;
        if (!Active)
        {
            if (!wanted || distance > Furthest || distance < -1f || speed > Fastest) return null;
            startedAt = now;
            pedal = power = 0f;
        }
        else if (now - wantedAt > (Waited > 0f ? HoldStopped : HoldSeconds) || distance < -3f)
        {
            startedAt = -1;
            return null;
        }

        // Waited long enough: nose out slowly, stopping again for anyone about to pass.
        if (Waited >= InchAfter) return hold ? Stop(0.5f) : Roll(speed);
        // Stopped short of the line: roll up to it.
        if (distance > 0.6f && speed < 0.8f && pedal > 0f && !hold) return Roll(speed);

        // Aim a little short: the pedal comes on gradually.
        float decel = speed * speed / (2 * MathF.Max(distance - 0.4f, 0.6f));
        float target = decel < 1.2f && distance > 3f ? 0.01f // roll up to the line, off the throttle
                     : distance <= 0.5f ? Math.Clamp(decel / 5f, 0.3f, 1f)
                     : Math.Clamp(decel / 5f, 0.2f, 1f);
        pedal = MathF.Min(target, pedal + (decel > 3.5f ? 2 * Easing : Easing));
        return pedal;
    }

    private float Stop(float amount)
    {
        power = 0f;
        return pedal = amount;
    }

    // Walking pace or slower, pushing a little harder if the truck does not move.
    private float Roll(float speed)
    {
        if (speed > 1.5f) return Stop(0.2f);
        if (speed > 1f) return 0.01f;
        power = power == 0f ? Creep : MathF.Min(MostCreep, power + 0.01f);
        return -power;
    }
}

/// <summary>Junctions that pop in and out are not real: wait for the same answer for a while.</summary>
public class Steady
{
    private const double Seconds = 3.0;

    private double since = -1, seen;
    private Verdict verdict;
    private Vector3 where;

    public bool Confirmed(double now, Verdict current, Vector3 at)
    {
        bool same = since >= 0 && current == verdict && now - seen < 0.5 && Vector3.Distance(at, where) < 15f;
        if (!same) (since, verdict, where) = (now, current, at);
        seen = now;
        return now - since >= Seconds;
    }
}
