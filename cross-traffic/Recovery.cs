using System.Numerics;

namespace CrossTraffic;

/// <summary>What the truck looks like this tick, as far as getting it unstuck goes.</summary>
public readonly record struct Stuck(
    double Now, bool Allowed, float Speed, int Gear, bool Kickdown, Vector3 At,
    bool NewDamage,      // damage went up this tick
    bool Contact,        // a standing vehicle touches your front bumper, in your lane
    bool Pushing,        // pedal down but not moving
    float Turned,        // degrees from where you pointed before this crash began; 0 if none
    bool Straight,       // trailers in line with the truck
    float Behind,        // metres free behind the last unit, in your lane
    bool Approaching);   // something in your lane behind is coming towards you

/// <summary>What to do with the pedals and gears this tick.</summary>
public readonly record struct Rescue(float Brake, float Throttle, bool Reverse, bool Drive, bool Owns, string? Panel, string? Note);

/// <summary>
///  After a crash with the assists driving. Spun round: holds the truck and calls you, never
///  drives on facing the traffic. Nosed into a stopped vehicle: stops, backs off a few metres
///  in reverse when the way behind is clear, then puts it back in drive. Every step checks the
///  game did what was asked; anything unexpected ends in holding still and calling you.
/// </summary>
public class Recovery
{
    public const float SpunDegrees = 100f;
    public const float Distance = 3.5f;     // metres to back off
    public const float Room = 3f;           // must stay free behind you after that
    private const float Creep = 1f;         // m/s, fastest it reverses

    public enum Phase { Idle, Spun, Stopping, Shifting, Backing, ToDrive, Held }
    public Phase Now { get; private set; } = Phase.Idle;

    private double since, pushedSince = -1, lastTrouble = -100, alarmed = -100, pressed = -100;
    private bool tried;
    private Vector3 start;
    private string held = "";
    private float wanted = Distance;        // metres this back-off is for
    private string tag = "CRASH";           // what the panel calls it

    /// <summary>Back off this far with the same checks as after a crash; used when stopped on the wrong side.</summary>
    public void BackUp(double now, float metres)
    {
        if (Now != Phase.Idle) return;
        wanted = metres;
        tag = "WRONG SIDE";
        Go(Phase.Stopping, now);
    }

    private void Go(Phase phase, double now)
    {
        Now = phase;
        since = now;
        if (phase is Phase.Shifting or Phase.ToDrive) pressed = -100; // first press straight away
    }

    public Rescue Step(in Stuck s)
    {
        double now = s.Now;
        string? note = null;
        if (s.Contact || s.NewDamage) lastTrouble = now;
        // A minute with nothing touching is a new incident: one more try allowed.
        if (now - lastTrouble > 60) tried = false;
        pushedSince = s.Contact && s.Pushing ? (pushedSince < 0 ? now : pushedSince) : -1;

        if (Now != Phase.Idle && (!s.Allowed || s.Kickdown))
        {
            // You took over. Left in reverse it still puts drive back first.
            if (s.Gear < 0 && Now is Phase.Backing or Phase.ToDrive)
            {
                if (Now != Phase.ToDrive) Go(Phase.ToDrive, now);
                return now - since > 4 ? new Rescue(0, 0, false, false, false, "STILL IN REVERSE: select drive", null)
                                        : ToDrive(s, null);
            }
            if (Now != Phase.Idle) note = "Recovery: you took over";
            Go(Phase.Idle, now);
            return new Rescue(0, 0, false, false, false, null, note);
        }
        if (!s.Allowed) return default;

        switch (Now)
        {
            case Phase.Idle:
                if (s.Turned > SpunDegrees)
                {
                    Go(Phase.Spun, now);
                    alarmed = -100;
                    return Spun(s, $"Recovery: truck spun round {s.Turned:F0}°, holding it, take over");
                }
                if (!tried && s.Contact && (s.NewDamage || (pushedSince >= 0 && now - pushedSince >= 2)))
                {
                    tried = true;
                    wanted = Distance;
                    tag = "CRASH";
                    Go(Phase.Stopping, now);
                    return new Rescue(0.5f, 0, false, false, false, "CRASH: stopping", "Recovery: nosed into a stopped vehicle, stopping");
                }
                return default;

            case Phase.Spun:
                return Spun(s, null);

            case Phase.Stopping:
                if (MathF.Abs(s.Speed) > 0.2f) since = now;
                if (now - since < 1) return new Rescue(0.5f, 0, false, false, false, $"{tag}: stopping", null);
                string? why = !s.Straight ? "trailer not straight"
                    : s.Approaching ? "traffic coming from behind"
                    : s.Behind < wanted + Room ? $"only {s.Behind:F0} m free behind"
                    : null;
                if (why != null) return Hold(now, $"can't back up: {why}");
                Go(Phase.Shifting, now);
                return Shift(s, "Recovery: way behind is clear, selecting reverse");

            case Phase.Shifting:
                if (s.Gear < 0)
                {
                    Go(Phase.Backing, now);
                    start = s.At;
                    return new Rescue(0, 0, false, false, true, $"{tag}: backing off", "Recovery: in reverse, backing off");
                }
                if (now - since > 3) return Hold(now, "reverse did not engage");
                return Shift(s, null);

            case Phase.Backing:
            {
                // Never throttle unless the game says reverse is in.
                if (s.Gear >= 0) return Hold(now, "fell out of reverse");
                float moved = Vector2.Distance(new(s.At.X, s.At.Z), new(start.X, start.Z));
                string? stop = moved >= wanted ? $"backed off {moved:F1} m"
                    : !s.Straight ? "trailer folding, stopped backing"
                    : s.Approaching || s.Behind < Room ? "something behind, stopped backing"
                    : now - since > Math.Max(10, 2.5 * wanted) ? "took too long backing"
                    : now - since > 2.5 && s.Speed > -0.2f ? "did not move back"
                    : null;
                if (stop != null)
                {
                    Go(Phase.ToDrive, now);
                    return ToDrive(s, $"Recovery: {stop}, back to drive");
                }
                float throttle = s.Speed > -0.6f * Creep ? 0.3f : s.Speed > -Creep ? 0.15f : 0f;
                return new Rescue(0, throttle, false, false, true, $"{tag}: backing off", null);
            }

            case Phase.ToDrive:
                if (s.Gear > 0)
                {
                    // Out of reverse: the usual brakes (collision stop and hold) take it from here.
                    Go(Phase.Idle, now);
                    return new Rescue(0.5f, 0, false, false, false, null, "Recovery: in drive again, handing back");
                }
                if (now - since > 4) return Hold(now, "still in reverse");
                return ToDrive(s, null);

            case Phase.Held:
                return new Rescue(0.5f, 0, false, false, false, $"{Stopped}: {held}. Take over", Alarm(now, null));
        }
        return default;
    }

    private Rescue Spun(in Stuck s, string? note) =>
        new(0.6f, 0, false, false, false, "SPUN ROUND: holding the truck, take over", Alarm(s.Now, note));

    // A pulse a second: the game takes it as a key press.
    private Rescue Shift(in Stuck s, string? note)
    {
        bool press = s.Now - pressed >= 1;
        if (press) pressed = s.Now;
        // A touch of brake so cruise control does not push on meanwhile.
        return new Rescue(0.15f, 0, press, false, true, $"{tag}: selecting reverse", note);
    }

    private Rescue ToDrive(in Stuck s, string? note)
    {
        bool press = s.Now - pressed >= 1;
        if (press) pressed = s.Now;
        return new Rescue(0, 0, false, press, true, $"{tag}: back to drive", note);
    }

    private string Stopped => tag == "CRASH" ? "STOPPED AFTER A CRASH" : "STOPPED, WRONG SIDE";

    private Rescue Hold(double now, string why)
    {
        held = why;
        Go(Phase.Held, now);
        alarmed = -100;
        return new Rescue(0.5f, 0, false, false, false, $"{Stopped}: {why}. Take over", Alarm(now, $"Recovery: {why}, holding the truck"));
    }

    // Says it again every 20 s, so someone away from the desk still hears it.
    private string? Alarm(double now, string? note)
    {
        if (note != null || now - alarmed >= 20)
        {
            alarmed = now;
            return note ?? "Recovery: still holding the truck, take over";
        }
        return null;
    }
}
