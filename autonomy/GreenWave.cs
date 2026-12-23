namespace Autonomy;

/// <summary>
///  A traffic light as the game numbers it (the same values as ETS2LA's TrafficLightState). In the recordings a light went
///  8 for 15 s, 1 for 2 s, 2 for 21 s and straight to 8 again; time_remaining is what is left of the state it is in.
/// </summary>
public enum LightPhase { Off = 0, AmberToRed = 1, Red = 2, AmberToGreen = 4, Green = 8, Sleep = 32 }

/// <summary>The light that is yours, as it is now.</summary>
/// <param name="Id">Tells one light from the next (anything that stays the same for one light).</param>
/// <param name="Left">Seconds left of this phase.</param>
/// <param name="Distance">Metres from the front bumper to the stop line.</param>
/// <param name="Queue">Vehicles standing at it in your lane: each needs time to get away.</param>
public readonly record struct LightAhead(int Id, LightPhase Phase, float Left, float Distance, int Queue = 0);

/// <summary>What to do about it.</summary>
/// <param name="Speed">Drive no faster than this (m/s), null: nothing to say.</param>
/// <param name="LiftOff">Red cannot be avoided: foot off, let it roll up to the line.</param>
/// <param name="GreenIn">Seconds until the green it aims at (0 while it is green), null when not aiming at one.</param>
public readonly record struct WaveOut(float? Speed, bool LiftOff, float? GreenIn, string Reason);

/// <summary>
///  Arriving on green: slows down a little early rather than stopping at the line and starting again. Never asks for more
///  than the set speed, and never hurries for a green that is about to end. It only knows the clock of the light, not the
///  traffic: whoever wires it keeps the usual distance and the usual braking for red on top.
/// </summary>
public sealed class GreenWave
{
    /// <summary>Slowest it asks for while aiming at a green, as a part of the set speed.</summary>
    public float Least { get; init; } = 0.6f;
    /// <summary>How hard it slows down (m/s²): lifting off and a brush of the brake.</summary>
    public float Ease { get; init; } = 0.8f;
    /// <summary>
    ///  How ETS2LA stops for a red light (m/s²), measured on 22 Dec 01:33:13. While it is red the truck stays outside that
    ///  curve: inside it ETS2LA brakes, and the wave is lost. It also means the clock may be wrong and nothing happens.
    /// </summary>
    public float Firm { get; init; } = 1.6f;
    /// <summary>
    ///  A green that ends only this long before the truck gets there is not given up (seconds): the lights stay amber for
    ///  2 s, and lifting off for a green it would just have made costs more than all the rest saves.
    /// </summary>
    public float Doubtful { get; init; } = 1.8f;

    private const float Hard = 3f, Far = 260f, Near = 5f, PerQueued = 2.2f, QueuedLength = 8f;

    // How long each phase lasts, learnt at the moment a light changes. Until seen: what the recordings showed.
    private readonly Dictionary<LightPhase, float> lasts = new()
        { [LightPhase.Green] = 15f, [LightPhase.AmberToRed] = 2f, [LightPhase.Red] = 21f, [LightPhase.AmberToGreen] = 0f };
    private readonly Dictionary<int, (LightPhase Phase, double At)> known = new();

    private int aimed = int.MinValue;       // the light it is busy with
    private double greenAt;                 // when the green it aims at begins, on the caller's clock
    private float? asked;
    private bool lifting;

    /// <summary>Seconds a phase lasts, as far as it knows.</summary>
    public float Lasts(LightPhase phase) => lasts.GetValueOrDefault(phase);

    /// <summary>
    ///  Tell it about every light in sight, not just yours: that is how it learns the length of the phases, which can only
    ///  be read just after a change.
    /// </summary>
    public void Watch(double now, int id, LightPhase phase, float left)
    {
        if (known.TryGetValue(id, out var was) && was.Phase != phase && now - was.At < 0.6 && left is > 0.5f and < 120f) lasts[phase] = left;
        if (known.Count > 200) known.Clear();
        known[id] = (phase, now);
    }

    /// <param name="set">What cruise control would drive (set speed or limit, the lower), m/s.</param>
    public WaveOut Step(double now, float speed, float set, LightAhead? light)
    {
        if (light is not { } l || l.Distance is < Near or > Far || set < 5f || speed < 2f || l.Left < 0f
            || l.Phase is not (LightPhase.Green or LightPhase.AmberToRed or LightPhase.Red or LightPhase.AmberToGreen))
        {
            aimed = int.MinValue;
            return Quiet("");
        }
        if (l.Id != aimed) (aimed, asked, lifting, greenAt) = (l.Id, null, false, double.MinValue);
        bool open = l.Phase == LightPhase.Green;
        // Too close to stop for a light that is just changing: carry on.
        if (l.Phase is LightPhase.Green or LightPhase.AmberToRed && !lifting && l.Distance < speed * speed / (2f * Hard)) return Quiet("");

        float green = lasts[LightPhase.Green], untilGreen = lasts[LightPhase.Red] + lasts[LightPhase.AmberToGreen];
        float cycle = green + lasts[LightPhase.AmberToRed] + untilGreen;
        float first = l.Phase switch
        {
            LightPhase.Green => l.Left - green,                 // began this long ago
            LightPhase.AmberToRed => l.Left + untilGreen,
            LightPhase.Red => l.Left + lasts[LightPhase.AmberToGreen],
            _ => l.Left,
        };

        // The green that is on (or comes next), and the one after it.
        float low = Least * set;
        for (int k = 0; k < 2; k++)
        {
            float from = first + k * cycle, closes = from + green + Doubtful;
            bool mine = asked != null && Math.Abs(now + from - greenAt) < 1.5;
            if (mine) closes += 0.7f;       // kept once chosen: a tenth of a second is no reason to change its mind
            if (Arrive(l.Distance, speed, set) > closes) continue;      // not even at full speed

            // Not too early: never nearer to a red light than it can still stop from that speed, and not before a queue has left.
            float free = from + l.Queue * PerQueued;
            bool Late(float v, float spare = 0f) => Arrive(l.Distance, speed, v) >= spare + (from > 0f ? free + v / (2f * Firm) : MathF.Max(free, 0f));
            if (Late(set))
            {
                bool eased = asked != null || lifting;
                Quiet("");
                return new(null, false, MathF.Max(0f, from), eased ? "green in time at your speed" : "");
            }
            // Even the slowest gets there too early, and all the more so for a later green. Once rolling, it wants to be sure.
            if (!Late(low, lifting ? 0.8f : 0f)) break;
            float a = low, b = set;         // the fastest that is not too early
            for (int i = 0; i < 14; i++)
            {
                float m = (a + b) * 0.5f;
                if (Late(m)) a = m; else b = m;
            }
            // Small changes are not worth passing on: the pedals would only fidget.
            asked = asked is { } was && mine && MathF.Abs(was - a) < 0.6f ? was : a;
            greenAt = now + from;
            lifting = false;
            return new(asked, false, MathF.Max(0f, from), $"green in {MathF.Max(0f, from):F0} s: {asked * 3.6f:F0} km/h gets there on it");
        }

        // Red when it gets there: roll up to the line instead of driving at it.
        float roll = MathF.Sqrt(2f * Ease * MathF.Max(l.Distance - 3f - l.Queue * QueuedLength, 0f) + 4f);
        asked = null;
        if (!lifting && roll > speed + 0.5f) return new(null, false, null, "");   // far off yet
        lifting = true;
        return new(MathF.Min(set, roll), true, null, open ? "green ends before you get there: rolling up to it" : "red when you get there: rolling up to it");
    }

    private WaveOut Quiet(string reason)
    {
        asked = null;
        lifting = false;
        return new(null, false, null, reason);
    }

    // Seconds to the line, slowing down (or gathering speed) from one speed to another on the way.
    private float Arrive(float distance, float from, float to)
    {
        float a = to < from ? Ease : 0.6f, need = MathF.Abs(to * to - from * from) / (2f * a);
        if (need <= distance) return MathF.Abs(to - from) / a + (distance - need) / MathF.Max(to, 0.5f);
        float end = MathF.Sqrt(MathF.Max(from * from + (to < from ? -2f : 2f) * a * distance, 0.25f));
        return 2f * distance / (from + end);
    }
}
