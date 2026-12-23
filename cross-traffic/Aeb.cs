using System.Numerics;

namespace CrossTraffic;

/// <summary>Another vehicle or trailer. Axis points along its length.</summary>
public readonly record struct Body(int Id, Vector3 Position, Vector3 Velocity, float TurnRate, float Length, Vector3 Axis)
{
    /// <summary>The way it is going or, standing, would go. The game's axis runs from the nose to the tail, so that is its opposite.</summary>
    public Vector3 Going => new Vector2(Velocity.X, Velocity.Z).Length() > 2f ? Vector3.Normalize(Velocity)
        : Axis == Vector3.Zero ? Vector3.Zero : -Vector3.Normalize(Axis);
}

/// <summary>Your front bumper, where you point, m/s, and how fast you are turning (right is positive).</summary>
public readonly record struct Self(Vector3 Front, Vector3 Forward, float Speed, float TurnRate, float Climb = 0f);

public readonly record struct Hit(int Id, float Seconds, float Closing = 0f);

/// <summary>
///  Collision warning and emergency braking from motion alone, so it works with no route
///  and with the autopilot off.
/// </summary>
public class Aeb
{
    private const float Horizon = 4f;         // seconds looked ahead
    private const float Dt = 0.1f;
    private const float MyRadius = 1.4f;      // half a truck's width
    private const float TheirRadius = 1.1f;
    private const float MinSpeed = 3f;        // leaves parking and docking to you
    private const double Sure = 0.4;          // must look the same this long
    private const float InMyLane = 2.6f;      // further from your lane line than this is another lane

    private const double Notice = 0.8;        // warned this long before it brakes

    private double since = -1, warned = -1, lastSeen, mutedUntil;
    private bool braking;

    /// <summary>
    ///  The soonest vehicle you would run into. With a lane path, traffic running along the
    ///  road only counts if it is in your lane; everything else is judged by how you both move.
    /// </summary>
    public static Hit? Predict(Self me, IEnumerable<Body> others, LanePath? lane = null,
                               Func<Body, LanePath?>? theirLane = null)
    {
        Hit? soonest = null;
        Vector2 forward = Vector2.Normalize(Flat(me.Forward));
        // Turning hard at town speed means you are leaving the lane we followed.
        if (me.Speed < 11f && MathF.Abs(me.TurnRate) > 0.12f) lane = null;

        var all = others as IReadOnlyList<Body> ?? others.ToList();
        foreach (var other in all)
        {
            Vector2 offset = Flat(other.Position - me.Front);
            if (offset.LengthSquared() > 150f * 150f || MathF.Abs(other.Position.Y - me.Front.Y) > 3f) continue;
            if (Vector2.Dot(offset, forward) < -1f) continue; // beside or behind: braking would not help
            if (me.Speed < 11f && Alongside(me, forward, other)) continue;

            Vector2 velocity = Flat(other.Velocity);
            Hit? hit;
            (float Along, float Side, Vector2 Direction)? spot = lane?.Locate(other.Position);
            bool alongside = spot is { } found && RunsAlong(other, found.Direction);
            if (alongside && MathF.Abs(spot!.Value.Side) <= InMyLane)
            {
                var (along, _, direction) = spot.Value;
                float gap = along - other.Length / 2;
                float closing = me.Speed - Vector2.Dot(velocity, direction);
                float seconds = closing > 0.5f ? gap / closing : float.MaxValue;
                hit = gap > 0f && seconds <= Horizon ? new Hit(other.Id, seconds, closing) : null;
            }
            else
            {
                // Their own road says where they are going: round a bend, away, or into you.
                LanePath? theirs = theirLane?.Invoke(other);
                if (alongside && theirs == null) continue; // in another lane
                hit = ByMotion(me, forward, other, lane, theirs);
                // At speed with no lane to go by, a long way out is mostly guesswork.
                if (lane == null && me.Speed > 20f && hit is { Seconds: > 1.5f }) hit = null;
            }
            if (hit != null && PassesOver(me, other, lane, hit.Value.Seconds)) hit = null;
            if (hit != null && (soonest == null || hit.Value.Seconds < soonest.Value.Seconds)
                && !Hidden(me.Front, forward, other, all, lane)) soonest = hit;
        }
        return soonest;
    }

    // A bridge or underpass: where the paths cross, one of you is well above the other. Level
    // here and now says nothing, as your road may be climbing over theirs.
    private static bool PassesOver(Self me, Body other, LanePath? lane, float seconds)
    {
        float mine = lane is { Points.Count: > 1 } ? lane.HeightAt(MathF.Max(me.Speed, 0f) * seconds)
                                                   : me.Front.Y + me.Climb * seconds;
        return MathF.Abs(mine - (other.Position.Y + other.Velocity.Y * seconds)) > 3.5f;
    }

    // Only the first vehicle is yours. One behind the car in front of you, or behind someone
    // standing between you, is that nearer one's problem.
    private static bool Hidden(Vector3 front, Vector2 forward, Body target, IReadOnlyList<Body> all, LanePath? lane)
    {
        Vector2 from = Flat(front), to = Flat(target.Position) - from;
        float far = to.Length();
        if (far < 6f) return false;
        Vector2 direction = to / far;

        foreach (var other in all)
        {
            if (other.Id == target.Id || MathF.Abs(other.Position.Y - front.Y) > 3f) continue;
            Vector2 offset = Flat(other.Position) - from;
            float along = Vector2.Dot(offset, direction);
            if (along < 1f || along > far - 4f) continue;

            bool inMyLane = lane?.Locate(other.Position) is { } spot
                ? spot.Along > 0f && MathF.Abs(spot.Side) <= 1.8f && RunsAlong(other, spot.Direction)
                : Vector2.Dot(offset, forward) > 0f && MathF.Abs(offset.X * forward.Y - offset.Y * forward.X) <= 1.8f
                  && RunsAlong(other, forward);
            // Your lead vehicle hides whoever is further up your lane, round bends too.
            if (inMyLane && lane?.Locate(other.Position) is { } lead && lane.Locate(target.Position) is { } theirs
                && MathF.Abs(theirs.Side) <= InMyLane && theirs.Along > lead.Along + 4f) return true;

            bool standing = Flat(other.Velocity).LengthSquared() < 4f;
            float aside = MathF.Abs(offset.X * direction.Y - offset.Y * direction.X);
            if ((inMyLane || standing) && aside < 1.6f) return true;
        }
        return false;
    }

    // Beside you, going your way and not moving over, as in a two-lane roundabout or at a
    // pull-away from the lights: braking for it would be wrong.
    private static bool Alongside(Self me, Vector2 forward, Body other)
    {
        Vector2 velocity = Flat(other.Velocity), heading = velocity;
        bool moving = velocity.LengthSquared() >= 4f;
        if (!moving) heading = Flat(other.Axis);
        if (heading.LengthSquared() < 0.01f) return false;
        float way = Vector2.Dot(Vector2.Normalize(heading), forward);
        if (moving ? way < 0.6f : MathF.Abs(way) < 0.6f) return false;

        Vector2 offset = Flat(other.Position - me.Front), right = new(-forward.Y, forward.X);
        if (offset.Length() > 25f) return false;
        float across = Vector2.Dot(offset, right);
        Vector2 outward = right;
        // While turning, "beside" follows your curve.
        if (MathF.Abs(me.TurnRate) > 0.08f && me.Speed > 1f)
        {
            float radius = me.Speed / me.TurnRate;
            Vector2 fromCentre = offset - right * radius;
            across = (fromCentre.Length() - MathF.Abs(radius)) * -MathF.Sign(radius);
            outward = Vector2.Normalize(fromCentre) * -MathF.Sign(radius);
        }
        float closingIn = -MathF.Sign(across) * Vector2.Dot(velocity, outward);
        return MathF.Abs(across) >= 2.4f && closingIn < 1.5f;
    }

    // Going with the road or against it, as opposed to crossing it.
    private static bool RunsAlong(Body other, Vector2 road)
    {
        Vector2 heading = Flat(other.Velocity);
        if (heading.LengthSquared() < 4f) heading = Flat(other.Axis); // stopped: which way it stands
        return heading.LengthSquared() > 0.01f && MathF.Abs(Vector2.Dot(Vector2.Normalize(heading), road)) > 0.9f;
    }

    // Moves you both on and sees if you touch. Anyone keeping a lane follows it.
    private static Hit? ByMotion(Self me, Vector2 forward, Body other, LanePath? mine, LanePath? theirs)
    {
        if (mine is { Points.Count: < 2 }) mine = null;
        if (theirs is { Points.Count: < 2 }) theirs = null;

        Vector2 at = Flat(me.Front), heading = forward;
        Vector2 them = Flat(other.Position), velocity = Flat(other.Velocity);
        Vector2 axis = other.Axis == Vector3.Zero ? forward : Vector2.Normalize(Flat(other.Axis));
        float theirSpeed = velocity.Length();
        Vector2 myOffset = mine == null ? default : at - mine.At(0).Position;
        Vector2 theirOffset = theirs == null ? default : them - theirs.At(0).Position;

        for (float t = 0; t <= Horizon; t += Dt)
        {
            if (mine != null)
            {
                (at, heading) = mine.At(me.Speed * t);
                at += myOffset;
            }
            if (theirs != null)
            {
                (them, axis) = theirs.At(theirSpeed * t);
                them += theirOffset;
                velocity = axis * theirSpeed;
            }
            // Already overlapping now is bad data or a trailer of your own.
            if (Touching(at, heading, them, axis, other.Length))
                return t > 0 ? new Hit(other.Id, t, (heading * me.Speed - velocity).Length()) : null;
            // Turning is only trusted for the first couple of seconds, and for a standing vehicle for less than one:
            // 12 Dec, turning at 14-40 km/h the extrapolated arc swept through 8 parked or waiting vehicles 5-28 m to the side.
            if (mine == null)
            {
                if (t < (theirSpeed < 1.5f ? 0.7f : 2f)) heading = Rotate(heading, me.TurnRate * Dt);
                at += heading * (me.Speed * Dt);
            }
            if (theirs == null)
            {
                if (t < 2f)
                {
                    velocity = Rotate(velocity, other.TurnRate * Dt);
                    axis = Rotate(axis, other.TurnRate * Dt);
                }
                them += velocity * Dt;
            }
        }
        return null;
    }

    /// <summary>An oncoming vehicle in the lane to your left that you would meet soon.</summary>
    public static Hit? OncomingOnLeft(Self me, IEnumerable<Body> others, LanePath? lane = null)
    {
        Hit? soonest = null;
        Vector2 forward = Vector2.Normalize(Flat(me.Forward)), right = new(-forward.Y, forward.X);
        // At speed only the next lane matters; slow, you may be turning across several.
        float reach = me.Speed > 11f ? 6.5f : 10f;
        foreach (var other in others)
        {
            Vector2 offset = Flat(other.Position - me.Front), velocity = Flat(other.Velocity);
            float along = Vector2.Dot(offset, forward), side = Vector2.Dot(offset, right);
            float towards = -Vector2.Dot(velocity, forward);
            // Already behind your bumper it has gone by, wherever the lane line would put it.
            if (along < 0f) continue;
            if (lane?.Locate(other.Position) is var (laneAlong, laneSide, direction))
                (along, side, towards) = (laneAlong, laneSide, -Vector2.Dot(velocity, direction));
            if (along < 0 || side < -reach || side > -1f || towards < 3f || towards < 0.8f * velocity.Length()) continue;

            float seconds = along / (towards + MathF.Max(me.Speed, 0f));
            if (seconds < 6f && !PassesOver(me, other, lane, seconds) && (soonest == null || seconds < soonest.Value.Seconds)) soonest = new Hit(other.Id, seconds);
        }
        return soonest;
    }

    /// <returns>Whether to warn, and how hard to brake (0 = not at all).</returns>
    public const float WarnDecel = 2f; // m/s² it would take to stop short

    public (bool Warn, float Brake) Step(double now, Hit? hit, float speed, bool kickdown)
    {
        if (braking && kickdown)
        {
            braking = false;
            mutedUntil = now + 5;
        }

        if (hit == null || (speed < MinSpeed && !braking))
        {
            if (braking && now - lastSeen < 0.6) return (true, 0.8f);
            braking = false;
            since = warned = -1;
            return (false, 0f);
        }

        lastSeen = now;
        if (since < 0) since = now;
        if (now - since < Sure) return (false, 0f);

        // The faster the gap closes, the earlier it takes. Creeping up on someone waits.
        float closing = hit.Value.Closing > 0f ? hit.Value.Closing : speed;
        float brakeAt = Math.Clamp(closing / 10f + 0.5f, 1f, 2.8f);
        float seconds = hit.Value.Seconds;
        // Creeping up on a queue at the lights is cruise control's job: only warn when it would
        // take real braking to stop short, a couple of metres back.
        float gap = closing * seconds;
        float needed = closing * closing / (2f * MathF.Max(gap - 2f, 0.5f));
        if (!braking && (seconds > brakeAt + 1.2f || (seconds > 1.2f && needed < WarnDecel)))
        {
            warned = -1;
            return (false, 0f);
        }
        if (warned < 0) warned = now;
        // Warning first, with time to react. Only with none left does it brake straight away.
        if (now >= mutedUntil && (seconds <= 1f || (seconds <= brakeAt && now - warned >= Notice))) braking = true;
        // Gently at first, harder as it gets closer.
        return (true, !braking ? 0f : seconds <= 1f ? 1f : seconds <= 1.6f ? 0.7f : 0.4f);
    }

    private bool holding;

    /// <summary>
    ///  After it braked you to a stop, keeps you stopped while what it stopped for still stands
    ///  right ahead: cruise control would otherwise roll you on into it. Kickdown or the vehicle
    ///  moving off lets go. Only its own stops: a queue you roll up to yourself is left alone.
    /// </summary>
    public bool Hold(float speed, float brake, bool stoppedAhead, bool kickdown)
    {
        if (brake > 0f && speed < 1f && stoppedAhead) holding = true;
        if (kickdown || !stoppedAhead || speed > MinSpeed) holding = false;
        return holding;
    }

    /// <summary>A vehicle standing still within a few metres in front of your bumper, in your lane.</summary>
    public static bool StoppedAhead(Self me, IEnumerable<Body> others, LanePath? lane, float within = 10f)
    {
        Vector2 forward = Vector2.Normalize(Flat(me.Forward)), right = new(-forward.Y, forward.X);
        foreach (var other in others)
        {
            if (Flat(other.Velocity).Length() > 1.5f) continue;
            Vector2 offset = Flat(other.Position - me.Front);
            float along = Vector2.Dot(offset, forward), side = Vector2.Dot(offset, right);
            if (lane?.Locate(other.Position) is var (laneAlong, laneSide, _)) (along, side) = (laneAlong, laneSide);
            if (along - other.Length / 2f < within && along > -1f && MathF.Abs(side) < 1.8f) return true;
        }
        return false;
    }

    private static bool Touching(Vector2 front, Vector2 heading, Vector2 centre, Vector2 axis, float length)
    {
        const float reach = MyRadius + TheirRadius;
        float half = MathF.Max(length / 2 - TheirRadius, 0f);
        for (float back = MyRadius; back <= 4f; back += 2.6f)
        {
            Vector2 mine = front - heading * back;
            // Closest point of their length to this part of you.
            float along = Math.Clamp(Vector2.Dot(mine - centre, axis), -half, half);
            if (Vector2.DistanceSquared(mine, centre + axis * along) < reach * reach) return true;
        }
        return false;
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);

    private static Vector2 Rotate(Vector2 v, float angle)
    {
        float sin = MathF.Sin(angle), cos = MathF.Cos(angle);
        return new Vector2(v.X * cos - v.Y * sin, v.X * sin + v.Y * cos);
    }
}
