namespace BlindSpotBeeper;

public enum HoldResult { Nothing, Start, Clear, GaveUp, Overridden, Released, Slowed }

/// <summary>
///  Decides when to brake for a lane change into an occupied lane.
///  Sides: -1 left, +1 right, 0 off.
/// </summary>
public class HoldLogic
{
    private const double TriggerSeconds = 2.0;     // later than this the truck has already moved over
    private const double ClearSeconds = 0.7;
    private const double GiveUpSeconds = 8.0;
    private const double IndicatorOffSeconds = 1.5;
    public const float MostSlowed = 15f;          // km/h: a gap is not worth more (96 to 4 km/h on 11 Dec)

    private int lastBlinker = 0;
    private bool used = false;                     // one brake per indication
    private double indicatedAt = 0, startedAt = 0, clearAt = -1, offAt = -1;

    /// <summary>The side we are braking for, 0 if none.</summary>
    public int HeldSide { get; private set; } = 0;

    public (HoldResult Result, int Side) Step(double now, int blinker, bool allowed, bool throttle,
                                              Func<int, bool> occupied, float slowed = 0f)
    {
        if (blinker != 0 && blinker != lastBlinker)
        {
            indicatedAt = now;
            used = false;
        }
        lastBlinker = blinker;

        if (HeldSide == 0)
        {
            if (blinker == 0 || used || !allowed || now - indicatedAt > TriggerSeconds || !occupied(blinker))
                return (HoldResult.Nothing, 0);

            HeldSide = blinker;
            used = true;
            startedAt = now;
            clearAt = offAt = -1;
            return (HoldResult.Start, blinker);
        }

        int side = HeldSide;
        if (!allowed || blinker == -side) return End(HoldResult.Released, side);
        if (throttle && now - startedAt > 0.5) return End(HoldResult.Overridden, side);
        if (now - startedAt > GiveUpSeconds) return End(HoldResult.GaveUp, side);
        if (slowed > MostSlowed) return End(HoldResult.Slowed, side); // lane guard still holds the change

        if (blinker != 0) offAt = -1;
        else if (offAt < 0) offAt = now;
        else if (now - offAt > IndicatorOffSeconds) return End(HoldResult.Released, side);

        if (occupied(side)) clearAt = -1;
        else if (clearAt < 0) clearAt = now;
        else if (now - clearAt >= ClearSeconds) return End(HoldResult.Clear, side);

        return (HoldResult.Nothing, 0);
    }

    private (HoldResult, int) End(HoldResult result, int side)
    {
        HeldSide = 0;
        return (result, side);
    }

    public void Reset()
    {
        HeldSide = 0;
        lastBlinker = 0;
    }
}
