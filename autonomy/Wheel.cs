namespace Autonomy;

/// <summary>Who may steer over whom, weakest first. ETS2LA's own lane assist is below all of them.</summary>
public enum Hand { None, LaneKeep, SteerGuard, QueuePush, TollGuide, Arrival, TightFit, BackOut, WrongSide, Swerve }

/// <summary>
///  One hand on the wheel. ETS2LA averages steering of equal weight, so two features steering at once end up between two
///  lines, where the pole stands. Each asks here before every send: the strongest that asked within the last moment has it.
///  Safe from any thread.
/// </summary>
public sealed class Wheel
{
    public const double Hold = 0.35;      // s: a feature on a 10 Hz tick may miss two
    public static readonly Wheel Shared = new();

    private readonly object gate = new();
    private Hand owner;
    private double until, sentAt = -100;
    private float sent;

    /// <summary>Asks for the wheel for the next moment. False: a stronger one has it, send nothing.</summary>
    /// <param name="steer">What is about to be sent.</param>
    public bool Take(Hand who, double now, float steer = 0f)
    {
        lock (gate)
        {
            if (now < until && owner > who) return false;
            (owner, until, sent, sentAt) = (who, now + Hold, steer, now);
            return true;
        }
    }

    /// <summary>Lets go. True: it was yours, so the wheel has to be put back (the game keeps the last steering sent).</summary>
    public bool Leave(Hand who, double now)
    {
        lock (gate)
        {
            if (owner != who) return owner == Hand.None || now >= until;
            (owner, until) = (Hand.None, 0);
            return true;
        }
    }

    /// <summary>Somebody stronger is steering: stand down, and do not count this as your own doing.</summary>
    public bool Above(Hand who, double now) { lock (gate) return now < until && owner > who; }

    public Hand Now(double now) { lock (gate) return now < until ? owner : Hand.None; }

    /// <summary>The steering last sent by one of ours, null when that is a while ago: how your own hands are told from it.</summary>
    public float? Sent(double now) { lock (gate) return now - sentAt < 0.4 ? sent : null; }

    /// <summary>One clock for everybody, seconds.</summary>
    public static double Time => System.Diagnostics.Stopwatch.GetTimestamp() / (double)System.Diagnostics.Stopwatch.Frequency;
}
