using System.Numerics;

namespace Autonomy;

/// <summary>
///  What cross traffic already works out every tick and the autonomy part needs too: the route, the map lane, the wheel.
///  Replaced as a whole ten times a second.
/// </summary>
public sealed record Facts
{
    public double Time { get; init; } = -100;
    /// <summary>Pathfinding's route ahead of the truck, every 2 m. Empty: none.</summary>
    public Vector3[] Route { get; init; } = Array.Empty<Vector3>();
    /// <summary>The same for twice as far. Only while standing for no known reason.</summary>
    public Vector3[] Further { get; init; } = Array.Empty<Vector3>();
    /// <summary>The green line: the map lane it would follow without a route.</summary>
    public Vector3[] Lane { get; init; } = Array.Empty<Vector3>();
    /// <summary>The game's GPS route as places, with the distance to the end the game gives them.</summary>
    public (Vector3 At, float ToEnd)[] Gps { get; init; } = Array.Empty<(Vector3, float)>();
    public bool NearDestination { get; init; }
    /// <summary>Curvature (right positive) per unit of steering: about -0.155.</summary>
    public float Gain { get; init; } = -0.155f;
    /// <summary>How the truck turns now, 1/m, right positive.</summary>
    public float Curvature { get; init; }
    /// <summary>Seconds you have been holding the wheel against the assists.</summary>
    public float YouSteer { get; init; }
    /// <summary>Vehicles that stand still, as boxes: solid like the rest.</summary>
    public Box[] Standing { get; init; } = Array.Empty<Box>();
    /// <summary>Moving and standing traffic along your lane, for the small signals between drivers.</summary>
    public RoadUser[] Others { get; init; } = Array.Empty<RoadUser>();
    /// <summary>1/m of your lane ahead, right positive.</summary>
    public float Bend { get; init; }
    /// <summary>Metres right of your lane's middle, and radians the lane points right of you; 99 when no lane is known.</summary>
    public float Off { get; init; } = 99f;
    public float Heading { get; init; }
    /// <summary>In the other direction's lane yourself.</summary>
    public bool Opposite { get; init; }
    /// <summary>Side of a lane change under way, -1 left, 1 right.</summary>
    public int Changing { get; init; }
    /// <summary>Metres to the next junction on the route, 999 if none.</summary>
    public float Junction { get; init; } = 999f;

    /// <summary>What it is standing or braking for that will pass by itself: a red light, a barrier, somebody ahead. Empty: nothing.</summary>
    public string Waits { get; init; } = "";
    /// <summary>Metres free of vehicles behind the rig, and whether one is coming up there.</summary>
    public float Behind { get; init; } = 99f;
    public bool Approaching { get; init; }

    private static volatile Facts now = new();
    public static Facts Now { get => now; set => now = value; }
    public bool Fresh(double time) => time - Time < 0.6;
}

/// <summary>
///  Going backwards, which only the autonomy part's way round something solid asks for. Cross traffic carries it out: the
///  pedals and gears are its own for as long as this is fresh, and its rollback guard stands by. Goes stale: that guard stops the truck.
/// </summary>
/// <param name="Throttle">In reverse this pushes backwards.</param>
/// <param name="Reverse">Press the key for reverse.</param>
/// <param name="Drive">Press the key for drive.</param>
public sealed record BackOrder(double Time, float Brake, float Throttle, bool Reverse, bool Drive, string Panel)
{
    private static volatile BackOrder? now;
    public static BackOrder? Now { get => now; set => now = value; }
    public bool Fresh(double time) => time - Time < 0.3;
}

/// <summary>
///  What the autonomy part wants from the pedals. Cross traffic, which owns them, takes it into account: the lowest speed of
///  everybody wins, and your own foot beats it.
/// </summary>
/// <param name="Cap">No faster than this, m/s; 0 to stand. Null: no wish.</param>
/// <param name="Hold">Drive this speed, also away from standing (into a yard). Null: only cap.</param>
/// <param name="StopIn">Metres left to something solid. Null: nothing in the way.</param>
/// <param name="End">The speed to be down to there: 0 to stand.</param>
public sealed record Wish(double Time, float? Cap, float? Hold, float? StopIn, string Why, float End = 0f)
{
    public static readonly Wish None = new(-100, null, null, null, "");
    private static volatile Wish now = None;
    public static Wish Now { get => now; set => now = value; }
    public bool Fresh(double time) => time - Time < 0.4;

    /// <summary>Pedal for a wished speed: above 0 brake, below 0 throttle.</summary>
    public static float Pedal(float speed, float? cap, float? hold, float? stopIn = null, float end = 0f)
    {
        // Something solid: what it takes to stand before it (or creep past), as soon as that is more than gentle. Full pedal is about 6 m/s².
        float must = 0f;
        if (stopIn is { } left)
        {
            float need = (speed * speed - end * end) / (2f * MathF.Max(left - 0.8f, 0.3f));
            if (need > 0.9f && speed > end + 0.3f) must = Math.Clamp(need / 5f, 0.15f, end > 0f ? 0.6f : 1f);
            else if (need > 0.9f && end <= 0f) must = 0.15f;
        }
        float most = MathF.Min(cap ?? float.MaxValue, hold ?? float.MaxValue);
        if (most == float.MaxValue) return must;
        if (most < 0.1f) return MathF.Max(must, speed < 0.2f ? 0.25f : Math.Clamp(0.12f + speed * 0.12f, 0.15f, 0.5f));
        float over = speed - most;
        if (over > 0.3f || must > 0f) return MathF.Max(must, Math.Clamp(over * 0.12f, 0.05f, 0.35f));
        if (hold != null && over < -0.2f) return -Math.Clamp(0.12f - over * 0.12f, 0.12f, 0.35f);
        return 0f;
    }
}
