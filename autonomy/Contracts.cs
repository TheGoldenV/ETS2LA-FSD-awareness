using System.Numerics;

namespace Autonomy;

/// <summary>The tightest spot found on the way ahead.</summary>
/// <param name="Ahead">Metres from the truck's front.</param>
/// <param name="Left">Metres of air on the left there, after any shift (below 0: it does not fit).</param>
/// <param name="Unit">Which part of the rig is tightest: 0 the truck, 1 the first trailer, and so on.</param>
public sealed record Pinch(float Ahead, Vector3 At, float Left, float Right, int Unit);

/// <summary>A place where the game wants something from you: press Enter, park, refuel.</summary>
public sealed record Spot(Vector3 At, Vector3 Forward, float Radius, string Label, float Distance);

/// <summary>
///  What the autonomy part knows right now, for drawing (AR and windows). Replaced as a whole, never changed in place.
///  Everything is in world coordinates; empty arrays when there is nothing to show.
/// </summary>
public sealed record View
{
    /// <summary>Where the laser beams end (static things and vehicles), with what they met.</summary>
    public (Vector3 At, bool Vehicle)[] Hits { get; init; } = Array.Empty<(Vector3, bool)>();
    /// <summary>The line the front of the truck means to follow, and the speed (m/s) it plans at each point.</summary>
    public Vector3[] Path { get; init; } = Array.Empty<Vector3>();
    public float[] Speeds { get; init; } = Array.Empty<float>();
    /// <summary>Outline of everything the whole rig will sweep over: left and right edge, front to back of the plan.</summary>
    public (Vector3 Left, Vector3 Right)[] Swept { get; init; } = Array.Empty<(Vector3, Vector3)>();
    /// <summary>The tightest spot ahead, null when there is plenty of room.</summary>
    public Pinch? Pinch { get; init; }
    /// <summary>The rig as it will stand at the tightest spot: one box per unit.</summary>
    public Box[] Ghost { get; init; } = Array.Empty<Box>();
    public float GhostY { get; init; }
    /// <summary>The line was moved aside to fit (else it is the route as it was).</summary>
    public bool Shifted { get; init; }
    /// <summary>It does not fit at all: stopping.</summary>
    public bool Blocked { get; init; }
    public Spot? Spot { get; init; }
    /// <summary>How far it can see along the crossing road, left and right (m), null when not at a crossing.</summary>
    public (float Left, float Right)? Sight { get; init; }
    /// <summary>0 to 1: how sure it is of the way ahead, and why not more.</summary>
    public float Confidence { get; init; } = 1f;
    public string ConfidenceWhy { get; init; } = "";
    /// <summary>One line for the window, "" when there is nothing to say.</summary>
    public string Headline { get; init; } = "";
}
