using System.Numerics;

namespace Autonomy;

/// <summary>Where one part of the rig is: the middle of its fixed axles, and the way it points (unit).</summary>
public readonly record struct RigPose(Vector2 Axle, Vector2 Forward)
{
    /// <summary>The point this many metres ahead of the axle (negative: behind it).</summary>
    public Vector2 At(float ahead) => Axle + Forward * ahead;
}

/// <summary>
///  One rigid part of the rig. Every length is in metres ahead of its fixed axle (negative: behind), because the axle is
///  the only point of it that never slides sideways.
/// </summary>
/// <param name="Pull">The point it is led by: the truck's steering reference point, a trailer's kingpin.</param>
/// <param name="Front">Its front end.</param>
/// <param name="Rear">Its tail.</param>
/// <param name="Hitch">Where it pulls the next one.</param>
public readonly record struct RigUnit(float Pull, float Front, float Rear, float HalfWidth, float Hitch)
{
    /// <param name="front">Rear axle to front bumper.</param>
    /// <param name="rear">Rear axle back to the tail (positive).</param>
    /// <param name="hitch">Hitch ahead of the rear axle.</param>
    /// <param name="reference">The point that follows the path, ahead of the rear axle. Left out: the front bumper, as in the rest of the plugin.</param>
    public static RigUnit Truck(float front, float rear, float halfWidth, float hitch = 0.6f, float? reference = null) =>
        new(MathF.Max(reference ?? front, 1f), front, -rear, halfWidth, hitch);

    /// <param name="toAxle">Kingpin back to the middle of the axles.</param>
    /// <param name="front">How far it sticks out ahead of the kingpin.</param>
    /// <param name="rear">Kingpin back to the tail.</param>
    /// <param name="hitch">Kingpin back to where it pulls the next one. Left out: at the tail.</param>
    public static RigUnit Trailer(float toAxle, float front, float rear, float halfWidth, float? hitch = null)
    {
        toAxle = MathF.Max(toAxle, 1f);
        return new(toAxle, toAxle + front, toAxle - rear, halfWidth, toAxle - (hitch ?? rear));
    }
}

/// <summary>
///  A truck and any number of trailers, and how they follow each other. Every part is drawn after the point that leads it and
///  cannot slide sideways at its axles, so it runs inside of a bend by an amount that builds up over a few of its own lengths.
/// </summary>
public sealed class RigModel
{
    private readonly RigUnit[] units;

    public RigModel(RigUnit truck, params RigUnit[] trailers) => units = trailers.Prepend(truck).ToArray();

    public ReadOnlySpan<RigUnit> Units => units;
    public int Count => units.Length;

    /// <summary>Front to tail with everything in line.</summary>
    public float Length
    {
        get
        {
            float axle = 0f, tail = units[0].Rear;
            for (int i = 1; i < units.Length; i++)
            {
                axle += units[i - 1].Hitch - units[i].Pull;
                tail = MathF.Min(tail, axle + units[i].Rear);
            }
            return units[0].Front - tail;
        }
    }

    public float WidestHalf => units.Max(u => u.HalfWidth);

    /// <summary>
    ///  From what the game reports. It says where each part's own hitch is, but not where a trailer pulls the next one, so that
    ///  is measured: where the next one's hitch is now.
    /// </summary>
    /// <param name="halfWidths">One per unit, truck first; the last one counts for any that are missing.</param>
    public static RigModel From(IReadOnlyList<BlindSpotBeeper.Unit> rig, IReadOnlyList<float> halfWidths)
    {
        float Half(int i) => halfWidths.Count == 0 ? 1.275f : halfWidths[Math.Min(i, halfWidths.Count - 1)];
        var made = new RigUnit[rig.Count];
        for (int i = 0; i < rig.Count; i++)
        {
            var u = rig[i];
            float hitch = u.Hook - u.Axle;
            if (i + 1 < rig.Count && (i > 0 || u.Hook == 0f))
            {
                Vector2 next = On(rig[i + 1], rig[i + 1].Hook), axle = On(u, u.Axle);
                hitch = Vector2.Dot(next - axle, Ahead(u));
            }
            made[i] = i == 0
                ? new RigUnit(MathF.Max(u.Front - u.Axle, 1f), u.Front - u.Axle, u.Rear - u.Axle, Half(i), hitch)
                : new RigUnit(MathF.Max(u.Hook - u.Axle, 1f), u.Front - u.Axle, u.Rear - u.Axle, Half(i), hitch);
        }
        return new RigModel(made[0], made[1..]);
    }

    /// <summary>Where every part is now.</summary>
    public static RigPose[] Poses(IReadOnlyList<BlindSpotBeeper.Unit> rig) => rig.Select(u => new RigPose(On(u, u.Axle), Ahead(u))).ToArray();

    private static Vector2 Ahead(BlindSpotBeeper.Unit u) => new(-MathF.Sin(u.Heading * MathF.Tau), -MathF.Cos(u.Heading * MathF.Tau));
    private static Vector2 On(BlindSpotBeeper.Unit u, float along) => new Vector2(u.Origin.X, u.Origin.Z) + Ahead(u) * along;

    /// <summary>The rig in one straight line, its steering reference point here.</summary>
    public RigPose[] Straight(Vector2 reference, Vector2 forward)
    {
        forward = Vector2.Normalize(forward);
        var poses = new RigPose[units.Length];
        Vector2 lead = reference;
        for (int i = 0; i < units.Length; i++)
        {
            poses[i] = new RigPose(lead - forward * units[i].Pull, forward);
            lead = poses[i].At(units[i].Hitch);
        }
        return poses;
    }

    public Box BoxOf(int unit, in RigPose pose)
    {
        ref readonly var u = ref units[unit];
        return new Box(pose.At((u.Front + u.Rear) / 2f), pose.Forward, (u.Front - u.Rear) / 2f, u.HalfWidth);
    }

    /// <summary>
    ///  Moves the whole rig on, its reference point straight to here. Exact for a straight move, so small steps along a bend
    ///  lose next to nothing: the angle between a part and the way its hitch moves fades with the distance pulled.
    /// </summary>
    public void Step(Span<RigPose> rig, Vector2 reference)
    {
        Vector2 to = reference;
        for (int i = 0; i < units.Length; i++)
        {
            ref readonly var u = ref units[i];
            Vector2 move = to - rig[i].At(u.Pull), forward = rig[i].Forward;
            float d = move.Length();
            if (d > 1e-5f)
            {
                move /= d;
                float sin = move.X * forward.Y - move.Y * forward.X, cos = Vector2.Dot(move, forward);
                // Pulled exactly backwards it could fold either way; a hair off that it is decided.
                float t = sin / MathF.Max(1f + cos, 1e-3f) * MathF.Exp(-d / u.Pull), q = 1f + t * t;
                (sin, cos) = (2f * t / q, (1f - t * t) / q);
                forward = Vector2.Normalize(new Vector2(move.X * cos - move.Y * sin, move.X * sin + move.Y * cos));
            }
            rig[i] = new RigPose(to - forward * u.Pull, forward);
            to = rig[i].At(u.Hitch);
        }
    }

    /// <summary>
    ///  Drives the reference point along a path and gives every part's box at each of its points: [point][unit]. A start beside
    ///  the path is closed in over the first metres rather than jumped.
    /// </summary>
    public Box[][] Simulate(ReadOnlySpan<Vector2> path, IReadOnlyList<RigPose> start)
    {
        var poses = start.ToArray();
        var boxes = new Box[path.Length][];
        Vector2 off = path.Length > 0 ? poses[0].At(units[0].Pull) - path[0] : default;
        float run = 0f;
        for (int i = 0; i < path.Length; i++)
        {
            Vector2 last = i > 0 ? path[i - 1] : path[i], leg = path[i] - last;
            float length = leg.Length();
            int parts = Math.Max(1, (int)MathF.Ceiling(length / 0.5f));
            for (int k = 1; k <= parts && length > 0f; k++) Step(poses, last + leg * ((float)k / parts) + off * Fade(run + length * k / parts));
            run += length;
            boxes[i] = new Box[units.Length];
            for (int u = 0; u < units.Length; u++) boxes[i][u] = BoxOf(u, poses[u]);
        }
        return boxes;
    }

    /// <summary>How much of a start beside the line is left after this many metres.</summary>
    public static float Fade(float run) => run >= 8f ? 0f : (1f - run / 8f) * (1f - run / 8f);
}
