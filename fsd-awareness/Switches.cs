namespace FsdAwareness;

/// <summary>Switches inside a feature, set from the FSD Awareness window.</summary>
public static class Switches
{
    /// <summary>Cross traffic steers through the middle of toll booths.</summary>
    public static volatile bool TollGuide = true;

    /// <summary>Cross traffic stops short of a dead queue and noses into the moving lane beside it.</summary>
    public static volatile bool QueuePush = true;
    public static volatile bool WrongSide = true;
    public static volatile bool SteerGuard = true;
}
