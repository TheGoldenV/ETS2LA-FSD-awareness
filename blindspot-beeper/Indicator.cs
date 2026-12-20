using ETS2LA.Backend.Events;
using ETS2LA.Game.Output;

namespace BlindSpotBeeper;

internal static class Indicator
{
    /// <summary>One press of the indicator stalk: -1 left, 1 right.</summary>
    public static void Press(ControlChannelDefinition channel, int side)
    {
        _ = GameOutput.Current;
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = channel,
            Properties = new ControlProperties { BooleanType = ControlBooleanType.TrueToToggle },
            Variables = side < 0 ? new ControlVariables { lblinker = true } : new ControlVariables { rblinker = true },
        });
    }
}
