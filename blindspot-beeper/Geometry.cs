using System.Numerics;

namespace BlindSpotBeeper;

/// <summary>
///  One rigid piece of your rig (truck or one trailer). Front and Rear are metres
///  along its own forward axis, measured from its origin.
/// </summary>
public readonly record struct Unit(Vector3 Origin, float Heading, float Front, float Rear)
{
    /// <summary>Metres ahead of the origin: the hitch (its own towards what pulls it; a truck's for the trailer), and the fixed axles' middle.</summary>
    public float Hook { get; init; }
    public float Axle { get; init; }

    /// <summary>
    ///  World position to (metres forward, metres right) of this unit.
    ///  SCS heading: 0..1, 0 = north (-Z), 0.25 = west (-X).
    /// </summary>
    public (float Along, float Side) ToLocal(Vector3 world)
    {
        float angle = Heading * MathF.Tau;
        float sin = MathF.Sin(angle), cos = MathF.Cos(angle);
        Vector3 d = world - Origin;
        return (-d.X * sin - d.Z * cos, d.X * cos - d.Z * sin);
    }
}

public static class Geometry
{
    // Tuning. Lanes in the game are about 4.5 m wide.
    public const float BehindMetres = 10f;     // watched distance behind the last unit
    public const float AheadMetres = 2f;       // watched distance ahead of the cab
    public const float MinSideMetres = 2f;     // closer to your centre line = your own lane
    public const float MaxSideMetres = 7f;     // further out = two lanes away
    public const float MaxHeightMetres = 3f;   // ignore bridges and underpasses
    public const float LaneMetres = 4.5f;

    /// <summary>
    ///  Which way a planned change goes (-1 left, +1 right) and over how many lanes.
    ///  ETS2LA can plan two or more at once. A target of 0 means no change.
    /// </summary>
    public static (int Side, int Lanes) Change(int lane, int target, int direction) =>
        target == 0 || target == lane ? (0, 0)
        : ((lane - target) * (direction == 1 ? -1 : 1) > 0 ? 1 : -1, Math.Abs(target - lane));

    /// <summary>How far ahead to look for something to pass: about four seconds of road.</summary>
    public static float LookAhead(float speed) => Math.Clamp(speed * 4f, 60f, 220f);

    /// <summary>
    ///  How far along a line a point is and how far off it, so a bend does not move a vehicle
    ///  into the next lane. Null beyond either end of the line.
    /// </summary>
    public static (float Along, float Off)? OnRoute(IReadOnlyList<Vector3> route, Vector3 point)
    {
        (float, float)? best = null;
        float nearest = float.MaxValue, run = 0f;
        for (int i = 0; i < route.Count - 1; i++)
        {
            var a = new Vector2(route[i].X, route[i].Z);
            Vector2 step = new Vector2(route[i + 1].X, route[i + 1].Z) - a;
            float length = step.Length();
            if (length < 0.05f) continue;
            float t = Vector2.Dot(new Vector2(point.X, point.Z) - a, step / length);
            float away = Vector2.Distance(new Vector2(point.X, point.Z), a + step / length * Math.Clamp(t, 0f, length));
            if (away < nearest)
            {
                nearest = away;
                bool beyond = i == 0 && t < 0f || i == route.Count - 2 && t > length;
                best = beyond ? null : (run + Math.Clamp(t, 0f, length), away);
            }
            run += length;
        }
        return best;
    }

    /// <summary>
    ///  Like OnRoute, but which side: metres along the line and metres to the right of it
    ///  (left is negative). Null beyond either end.
    /// </summary>
    public static (float Along, float Side)? Locate(IReadOnlyList<Vector3> route, Vector3 point)
    {
        (float, float)? best = null;
        float nearest = float.MaxValue, run = 0f;
        var p = new Vector2(point.X, point.Z);
        for (int i = 0; i < route.Count - 1; i++)
        {
            var a = new Vector2(route[i].X, route[i].Z);
            Vector2 step = new Vector2(route[i + 1].X, route[i + 1].Z) - a;
            float length = step.Length();
            if (length < 0.05f) continue;
            Vector2 dir = step / length;
            float t = Vector2.Dot(p - a, dir);
            float away = Vector2.Distance(p, a + dir * Math.Clamp(t, 0f, length));
            if (away < nearest)
            {
                nearest = away;
                bool beyond = i == 0 && t < 0f || i == route.Count - 2 && t > length;
                best = beyond ? null : (run + Math.Clamp(t, 0f, length), Vector2.Dot(p - a, new Vector2(-dir.Y, dir.X)));
            }
            run += length;
        }
        return best;
    }

    /// <summary>How far out to watch when crossing this many lanes.</summary>
    public static float SideReach(int lanes) => MaxSideMetres + LaneMetres * Math.Max(lanes - 1, 0);

    // The game gives axle positions but not body length, so these are estimates.
    private const float TruckFrontOverhang = 1.5f;
    private const float TruckRearOverhang = 1f;
    private const float TrailerFrontOverhang = 1.5f;
    private const float TrailerRearOverhang = 2.5f;

    /// <summary>Wheel positions are local to the unit, with -Z pointing forward.</summary>
    public static Unit Truck(Vector3 origin, float heading, IEnumerable<Vector3> wheels, float hook = 0f)
    {
        var along = wheels.Select(w => -w.Z).ToArray();
        return new Unit(origin, heading,
            along.Max() + TruckFrontOverhang,
            along.Min() - TruckRearOverhang)
        {
            Hook = hook,
            Axle = along.Where(a => a < along.Max() - 2f).DefaultIfEmpty(along.Min()).Average(),
        };
    }

    public static Unit Trailer(Vector3 origin, float heading, Vector3 hook, IEnumerable<Vector3> wheels)
    {
        var along = wheels.Select(w => -w.Z).ToArray();
        return new Unit(origin, heading,
            Math.Max(-hook.Z, along.Max()) + TrailerFrontOverhang,
            along.Min() - TrailerRearOverhang) { Hook = -hook.Z, Axle = along.Average() };
    }

    /// <summary>
    ///  Is a vehicle (centre + length) in the blind spot on one side of the rig?
    ///  side: -1 = left, +1 = right. Units are ordered truck first.
    /// </summary>
    public static bool InBlindSpot(IReadOnlyList<Unit> rig, Vector3 center, float length, int side,
                                   float behind = BehindMetres, float reach = MaxSideMetres)
    {
        for (int i = 0; i < rig.Count; i++)
        {
            Unit unit = rig[i];
            if (MathF.Abs(center.Y - unit.Origin.Y) > MaxHeightMetres) continue;

            var (along, across) = unit.ToLocal(center);
            across *= side;
            if (across < MinSideMetres || across > reach) continue;

            float front = unit.Front + (i == 0 ? AheadMetres : 0f);
            float rear = unit.Rear - (i == rig.Count - 1 ? behind : 0f);
            if (along + length / 2 >= rear && along - length / 2 <= front)
                return true;
        }
        return false;
    }

    /// <summary>
    ///  Whether a vehicle's own straight ahead runs into your rig from behind. Angled across
    ///  its lane, you can have one in the "blind spot" that is simply queued behind you.
    /// </summary>
    public static bool Follows(IReadOnlyList<Unit> rig, Vector3 center, Vector3 theirForward, float length)
    {
        var going = new Vector2(theirForward.X, theirForward.Z);
        if (going.LengthSquared() < 0.01f) return false;
        going = Vector2.Normalize(going);

        bool inItsWay = false;
        float nose = length / 2 - 1f;
        foreach (var unit in rig)
        {
            float angle = unit.Heading * MathF.Tau;
            var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
            for (float at = unit.Rear; at <= unit.Front + 0.01f; at += (unit.Front - unit.Rear) / 6f)
            {
                Vector3 p = unit.Origin + forward * at - center;
                float along = p.X * going.X + p.Z * going.Y, across = MathF.Abs(p.X * going.Y - p.Z * going.X);
                if (across < 4f && along <= nose) return false;   // some of you is beside it
                if (across < 1.8f) inItsWay = true;
            }
        }
        return inItsWay;
    }

    /// <summary>
    ///  How far behind to watch: further for a vehicle that is catching up, so
    ///  there are still about two seconds of warning.
    /// </summary>
    public static float BehindReach(float theirSpeed, float mySpeed) =>
        Math.Min(BehindMetres + Math.Max(0f, theirSpeed - mySpeed) * 2f, 40f);

    public const float ChangeSeconds = 5f;     // about how long ETS2LA takes over a lane change

    /// <summary>
    ///  Further back than the blind spot: will this vehicle reach your tail before a lane
    ///  change started now is over? going is the way it is moving, closing how much faster
    ///  than you it is. The road behind may bend, so its heading says which lane it is in.
    /// </summary>
    public static bool ComingUp(IReadOnlyList<Unit> rig, Vector3 center, Vector3 going, float length,
                                float closing, int side, int lanes = 1)
    {
        if (closing < 2f || going == Vector3.Zero) return false;
        Unit tail = rig[^1];
        var (along, across) = tail.ToLocal(center);
        float gap = tail.Rear - (along + length / 2);
        if (gap < 0f || gap > MathF.Min(BehindMetres + closing * ChangeSeconds, 150f)) return false;
        if (MathF.Abs(center.Y - tail.Origin.Y) > MaxHeightMetres + gap * 0.05f) return false; // allow for a slope

        var (forward, right) = tail.ToLocal(tail.Origin + going);
        float turned = MathF.Atan2(right, forward);
        if (MathF.Abs(turned) > 1f) return false; // not travelling your way
        // On a bend, a car in a lane sits off to the side by half the angle between you.
        float offset = (across - along * MathF.Tan(turned / 2)) * side;
        return offset >= MinSideMetres && offset <= SideReach(lanes);
    }

    /// <summary>
    ///  Ground quads (4 world corners each) covering the watched area on one side,
    ///  cut into short pieces so the overlay can draw the ones in view.
    /// </summary>
    public static List<Vector3[]> Zones(IReadOnlyList<Unit> rig, int side)
    {
        var quads = new List<Vector3[]>();
        for (int i = 0; i < rig.Count; i++)
        {
            Unit unit = rig[i];
            float front = unit.Front + (i == 0 ? AheadMetres : 0f);
            float rear = unit.Rear - (i == rig.Count - 1 ? BehindMetres : 0f);
            float angle = unit.Heading * MathF.Tau;
            var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
            var right = new Vector3(MathF.Cos(angle), 0, -MathF.Sin(angle));

            for (float a = rear; a < front; a += 4f)
            {
                float b = Math.Min(a + 3.6f, front);
                Vector3 inner = right * side * 2.5f, outer = right * side * 6.5f;
                quads.Add(new[]
                {
                    unit.Origin + forward * a + inner,
                    unit.Origin + forward * b + inner,
                    unit.Origin + forward * b + outer,
                    unit.Origin + forward * a + outer,
                });
            }
        }
        return quads;
    }

    /// <summary>Roughly how far inside your turn a trailer runs, in metres.</summary>
    public static float TrailerCut(float rigLength, float speed, float turnRate)
    {
        float trailer = MathF.Max(rigLength - 4f, 0f); // less the cab
        float radius = speed / MathF.Max(MathF.Abs(turnRate), 0.001f);
        return Math.Clamp(trailer * trailer / (2f * MathF.Max(radius, 8f)), 0f, 4.5f);
    }

    /// <summary>Is a vehicle where a trailer is about to sweep? side is the inside of the turn.</summary>
    public static bool InTrailerSweep(IReadOnlyList<Unit> rig, Vector3 center, float length, int side, float cut)
    {
        for (int i = 1; i < rig.Count; i++)
        {
            Unit unit = rig[i];
            if (MathF.Abs(center.Y - unit.Origin.Y) > MaxHeightMetres) continue;
            var (along, across) = unit.ToLocal(center);
            across *= side;
            // Half your width and half theirs, plus what the trailer cuts.
            if (across > 1f && across < 2.3f + cut
                && along + length / 2 >= unit.Rear - 1f && along - length / 2 <= unit.Front)
                return true;
        }
        return false;
    }

    /// <summary>Overall length with everything in a straight line.</summary>
    public const float RouteStep = 2f;

    /// <summary>
    ///  Is the indicator for a corner rather than a lane change? Route points are RouteStep
    ///  apart and start about 16 m behind the truck.
    /// </summary>
    public static bool IsTurning(IReadOnlyList<Vector3> route, int side)
    {
        Vector2 Direction(int i) => Vector2.Normalize(new Vector2(route[i + 1].X - route[i].X, route[i + 1].Z - route[i].Z));

        for (int i = 1; i < route.Count - 1; i++)
        {
            Vector2 first = Direction(0), now = Direction(i);
            float angle = MathF.Atan2(Vector2.Dot(now, new Vector2(-first.Y, first.X)), Vector2.Dot(now, first));
            if (angle * side > 0.7f) return true;                       // bends the way you indicate
            if (i * RouteStep <= 40f && MathF.Abs(angle) > 0.7f) return true; // you are at a corner
        }
        return false;
    }

    public static float RigLength(IReadOnlyList<Unit> rig)
    {
        Unit truck = rig[0];
        float rearmost = truck.Rear;
        foreach (var unit in rig.Skip(1))
        {
            // Where this unit's tail sits in the truck's frame.
            float angle = unit.Heading * MathF.Tau;
            var tail = unit.Origin + new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle)) * unit.Rear;
            rearmost = Math.Min(rearmost, truck.ToLocal(tail).Along);
        }
        return truck.Front - rearmost;
    }
}
