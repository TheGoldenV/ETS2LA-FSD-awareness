using ETS2LA.Backend.Events;
using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;

namespace BlindSpotBeeper;

/// <summary>Brakes through ETS2LA's output, over the top of cruise control.</summary>
internal static class Pedal
{
    /// <summary>Call every tick while braking, then Release once.</summary>
    public static void Brake(ControlChannelDefinition channel, float amount, GameTelemetryData data)
    {
        // Holding the brake at a standstill can select reverse on some gearbox settings.
        if (data.truckInt.gear < 0) amount = 0f;
        else if (Rig.Speed(data) < 0.5f) amount = Math.Min(amount, 0.15f);

        // Pedals are averaged by weight: somebody easing off at the same moment must not halve an emergency stop.
        Send(channel, amount, amount > 0.4f ? 2000f : 100f);
    }

    /// <summary>
    ///  Writes the pedal back to zero. Going quiet is not enough: with no cruise control
    ///  running, ETS2LA would leave the last value pressed.
    /// </summary>
    public static void Release(ControlChannelDefinition channel) => Send(channel, 0f);

    /// <summary>
    ///  Throttle over cruise control (weight 1), 0 to 1. ETS2LA averages pedal requests by
    ///  weight, so this stays far below a brake's 100: an emergency stop still wins.
    /// </summary>
    public static void Drive(ControlChannelDefinition channel, float amount, float weight = 8f) => Send(channel, -Math.Clamp(amount, 0f, 1f), weight);

    /// <summary>Brakes in reverse too, for stopping a truck that rolls back.</summary>
    public static void Hold(ControlChannelDefinition channel, float amount) => Send(channel, amount);

    private static void Send(ControlChannelDefinition channel, float amount, float weight = 100f)
    {
        _ = GameOutput.Current; // makes sure something is listening
        // Negative acceleration brakes. The heavy weight outvotes cruise control.
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = channel,
            Properties = new ControlProperties { Weight = weight },
            Variables = new ControlVariables { aforward = -amount },
        });
    }
}
