using System.Collections.Concurrent;
using System.Diagnostics;
using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;

namespace BlindSpotBeeper;

/// <summary>
///  What ETS2LA itself is sending as throttle. The game counts that in "your" throttle, so
///  cruise control at half throttle looked like you pressing the pedal (and muted the barrier
///  stop). Your own foot is the rest: <see cref="Rig.YourThrottle"/>.
/// </summary>
public static class OutputWatch
{
    private static readonly Stopwatch clock = Stopwatch.StartNew();
    private static readonly ConcurrentDictionary<string, (double T, double Life, float Weight, float Value)> sent = new();

    private static double stalk = -100;

    /// <summary>Seconds since ETS2LA or any plugin pressed the indicator stalk. Yours goes straight to the game and is not seen here.</summary>
    public static double SinceStalk => clock.Elapsed.TotalSeconds - Volatile.Read(ref stalk);

    /// <summary>Every control event on the bus (from the FSD Awareness plugin).</summary>
    public static void Seen(ControlEvent e)
    {
        try
        {
            if (e.Variables?.lblinker == true || e.Variables?.rblinker == true) stalk = clock.Elapsed.TotalSeconds;
            if (e.ChannelDefinition?.Id is not { } id || e.Variables?.aforward is not float v) return;
            sent[id] = (clock.Elapsed.TotalSeconds, Math.Max(e.ChannelDefinition.Timeout, 0.2) + 0.15, e.Properties?.Weight ?? 1f, v);
        }
        catch { } // never break the bus
    }

    /// <summary>
    ///  The same throttle added up instead of averaged. The game's "your throttle" is a sum: 15 Dec recordings show it
    ///  at 2.0 with the game throttle at 1.0 while ETS2LA's two channels each sent 1.0, which the average (1.0) left
    ///  as 1.0 of "you pressing the pedal".
    /// </summary>
    public static float Total()
    {
        double now = clock.Elapsed.TotalSeconds;
        float sum = 0f;
        foreach (var (_, c) in sent)
            if (now - c.T <= c.Life) sum += Math.Max(0f, c.Value);
        return Math.Min(sum, 2f);
    }

    /// <summary>The hardest brake anybody on the bus asks for just now, 0 to 1.</summary>
    public static float Brake()
    {
        double now = clock.Elapsed.TotalSeconds;
        float most = 0f;
        foreach (var (_, c) in sent)
            if (now - c.T <= c.Life) most = Math.Max(most, -c.Value);
        return Math.Min(most, 1f);
    }

    /// <summary>The throttle ETS2LA writes now, merged as the game output merges it (0..1).</summary>
    public static float Throttle()
    {
        double now = clock.Elapsed.TotalSeconds;
        float weights = 0f, sum = 0f;
        foreach (var (_, c) in sent)
        {
            if (now - c.T > c.Life) continue;
            weights += c.Weight;
            sum += c.Weight * c.Value;
        }
        return weights > 0f ? Math.Clamp(sum / weights, 0f, 1f) : 0f;
    }
}
