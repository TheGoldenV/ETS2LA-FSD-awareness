namespace BlindSpotBeeper;

/// <summary>Whether a lane change still fits, and when to signal out of a roundabout.</summary>
public static class ChangeMath
{
    /// <summary>
    ///  No sane way to get that far aside in the road that is left: more than 2 m/s sideways, or under a second and a half.
    /// </summary>
    public static bool TooLate(float room, float speed, float aside) =>
        speed > 8f && room < speed * Math.Max(aside / 2f, aside > 1f ? 1.5f : 0f);

    /// <summary>
    ///  A vehicle in the lane you are moving into that you would end up on top of. 21 Dec 22:43:46: a change right at 50 km/h
    ///  behind cars doing 40 to 46, 30 m ahead, ended 5 m behind them in a full stop.
    /// </summary>
    public static bool TooClose(float front, float speed, IEnumerable<(float Along, float Length, float Speed)> cars)
    {
        foreach (var c in cars)
        {
            float gap = c.Along - c.Length / 2f - front;
            if (c.Along + c.Length / 2f > front - 2f && gap < Math.Max(10f, 0.8f * speed) + Math.Max(speed - c.Speed, 0f) * 6f) return true;
        }
        return false;
    }

    /// <summary>Time for the indicator out of a roundabout: about four seconds before you leave it, once past the exit before.</summary>
    public static bool SignalOut(float left, float speed) => left > 0f && left < Math.Clamp(speed * 4f, 18f, 35f);
}
