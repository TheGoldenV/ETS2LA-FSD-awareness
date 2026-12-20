namespace BlindSpotBeeper;

/// <summary>A vehicle in the target lane: metres ahead of the truck's origin, length, m/s.</summary>
public readonly record struct LaneCar(float Along, float Length, float Speed);

public static class MergePlanner
{
    private const float Braking = 1f;       // m/s², gentle
    private const float Accelerating = 0.4f; // m/s², a loaded truck
    private const float Horizon = 8f;        // seconds looked ahead
    private const float StepKmh = 5f;
    private const int Steps = 4;             // so at most 20 km/h slower
    private const float SlowingCosts = 4f;   // seconds a slower speed has to make up for

    public const float MinTarget = 35f / 3.6f; // stays above the hold's 30 km/h cut-off

    /// <summary>
    ///  Seconds until the lane beside the whole rig stays free for one second if
    ///  we head for targetSpeed. Null if that does not happen in time.
    /// </summary>
    public static float? TimeToGap(float front, float rear, float speed, float targetSpeed,
                                   IReadOnlyList<LaneCar> cars) => TimeToGap(front, rear, speed, targetSpeed, cars, out _);

    /// <summary>
    ///  Where the gap you are waiting for is right now, as metres ahead of the truck's
    ///  origin to its middle, and how long until you are beside it.
    /// </summary>
    public static (float Middle, float Seconds)? Slot(float front, float rear, float speed, float targetSpeed,
                                                      IReadOnlyList<LaneCar> cars)
    {
        if (TimeToGap(front, rear, speed, targetSpeed, cars, out float travelled) is not float time) return null;
        time = Math.Max(time, 0f);
        float middle = (front + rear) / 2;
        // The gap moves along with the vehicle nearest to it.
        float pace = speed, nearest = float.MaxValue;
        foreach (var car in cars)
        {
            float away = MathF.Abs(car.Along + car.Speed * time - travelled - middle);
            if (away < nearest) (nearest, pace) = (away, car.Speed);
        }
        return (middle + travelled - pace * time, time);
    }

    /// <summary>
    ///  The free stretch of the other lane around a spot, from the vehicle behind it to the one
    ///  ahead, so it grows, shrinks and moves with them. With no room there yet, your own length.
    /// </summary>
    public static (float Middle, float Length) Between(float middle, float length, IReadOnlyList<LaneCar> cars)
    {
        float top = middle + 30f, bottom = middle - 30f; // as far as it is drawn on an empty road
        foreach (var car in cars)
        {
            if (car.Along >= middle) top = Math.Min(top, car.Along - car.Length / 2);
            else bottom = Math.Max(bottom, car.Along + car.Length / 2);
        }
        return top - bottom < 2f ? (middle, length) : ((top + bottom) / 2, top - bottom);
    }

    /// <summary>
    ///  Room to move over right now: nothing within 10 m behind or 15 m ahead of the rig,
    ///  with more asked of a vehicle that is closing from behind or that you are closing on.
    /// </summary>
    public static bool Fits(float front, float rear, float speed, IReadOnlyList<LaneCar> cars)
    {
        foreach (var car in cars)
        {
            float fromBehind = MathF.Max(car.Speed - speed, 0f) * 4f;
            float ontoIt = MathF.Max(speed - car.Speed, 0f) * 3f;
            if (car.Along + car.Length / 2 + fromBehind >= rear - 10f &&
                car.Along - car.Length / 2 - ontoIt <= front + 15f) return false;
        }
        return true;
    }

    /// <summary>
    ///  The nearest stretch of the other lane the rig fits in: how many metres you must gain
    ///  on it (negative to drop back) and the speed that gets you there and keeps you there.
    ///  Falling back counts for more than pulling ahead. Speed 0 with nobody near to go by.
    /// </summary>
    public static (float Offset, float Speed) Return(float front, float rear, float speed, float ceiling,
                                                     IReadOnlyList<LaneCar> cars)
    {
        float bestOffset = 0f, bestSpeed = 0f, bestCost = float.MaxValue, from = float.NegativeInfinity;
        LaneCar? behind = null;
        var sorted = cars.OrderBy(c => c.Along - c.Length / 2).ToList();
        for (int i = 0; i <= sorted.Count; i++)
        {
            LaneCar? ahead = i < sorted.Count ? sorted[i] : null;
            float to = ahead is { } a ? a.Along - a.Length / 2 : float.PositiveInfinity;
            // A little more than Fits asks for, so arriving counts.
            float least = from + 12f - rear, most = to - 17f - front;
            if (least <= most)
            {
                float offset = Math.Clamp(0f, least, most);
                float cost = offset < 0f ? -offset * 1.5f : offset;
                // No use aiming ahead of someone you are not allowed to outrun.
                bool reachable = offset <= 0f || behind is not { } slower || ceiling - slower.Speed >= 1.5f;
                if (reachable && cost < bestCost)
                {
                    float pace = offset > 0f ? behind?.Speed ?? speed
                               : offset < 0f ? ahead?.Speed ?? speed
                               : ahead is { } n && n.Along - n.Length / 2 - front < 60f ? n.Speed
                               : behind is { } b && rear - (b.Along + b.Length / 2) < 40f ? b.Speed + 1f
                               : 0f;
                    bestSpeed = offset == 0f ? pace
                              : Math.Clamp(pace + Math.Clamp(offset * 0.25f, -6f, 6f), MinTarget, Math.Max(ceiling, MinTarget));
                    (bestOffset, bestCost) = (offset, cost);
                }
            }
            if (ahead is { } car && car.Along + car.Length / 2 > from) (from, behind) = (car.Along + car.Length / 2, car);
        }
        return (bestOffset, bestSpeed);
    }

    /// <summary>
    ///  Someone in the other lane ahead of you whom you would be on top of within a few
    ///  seconds of moving over. Give oncoming vehicles a negative speed.
    /// </summary>
    public static bool Ahead(float front, float speed, IReadOnlyList<LaneCar> cars)
    {
        foreach (var car in cars)
        {
            float reach = front + 10f + MathF.Max(speed - car.Speed, 0f) * 4f;
            if (car.Along + car.Length / 2 > front - 2f && car.Along - car.Length / 2 < reach) return true;
        }
        return false;
    }

    private static float? TimeToGap(float front, float rear, float speed, float targetSpeed,
                                    IReadOnlyList<LaneCar> cars, out float distance)
    {
        distance = 0f;
        const float dt = 0.1f;
        float v = speed, travelled = 0f;
        int clear = 0;

        for (int step = 0; step * dt <= Horizon; step++)
        {
            float t = step * dt;
            bool blocked = false;
            foreach (var car in cars)
            {
                float along = car.Along + car.Speed * t - travelled;
                float behind = Geometry.BehindReach(car.Speed, v);
                if (along + car.Length / 2 >= rear - behind &&
                    along - car.Length / 2 <= front + Geometry.AheadMetres)
                {
                    blocked = true;
                    break;
                }
            }

            clear = blocked ? 0 : clear + 1;
            if (clear == 1) distance = travelled;
            if (clear >= 10) return t - 0.9f;

            v = targetSpeed < v ? Math.Max(targetSpeed, v - Braking * dt)
                                : Math.Min(targetSpeed, v + Accelerating * dt);
            travelled += v * dt;
        }
        return null;
    }

    /// <summary>
    ///  Picks the speed that reaches a gap, strongly preferring to speed up: slowing has to
    ///  save several seconds, or be the only way. Faster only up to ceiling.
    ///  Keeps baseSpeed if nothing helps.
    /// </summary>
    public static float ChooseSpeed(float front, float rear, float speed, float baseSpeed,
                                    IReadOnlyList<LaneCar> cars, float ceiling = 0f)
    {
        float best = baseSpeed, bestScore = float.MaxValue;
        int up = ceiling > baseSpeed ? (int)MathF.Ceiling((ceiling - baseSpeed) / (StepKmh / 3.6f)) : 0;
        for (int i = -up; i <= Steps; i++)
        {
            float target = i < 0 ? MathF.Min(ceiling, baseSpeed - i * StepKmh / 3.6f) : baseSpeed - i * StepKmh / 3.6f;
            if (target < MinTarget) break;

            float? time = TimeToGap(front, rear, speed, target, cars);
            if (time == null) continue;

            float score = target >= baseSpeed ? time.Value + (target - baseSpeed) * 0.2f
                                              : time.Value + SlowingCosts + (baseSpeed - target) * 0.6f;
            if (score < bestScore) (best, bestScore) = (target, score);
        }
        return best;
    }
}

public enum MergeResult { Nothing, Adjust, Restore, Overridden }

/// <summary>
///  Borrows the cruise set speed for a merge and gives it back. All speeds in m/s.
/// </summary>
public class MergeAssist
{
    private const float MinSpeed = 40f / 3.6f;
    private const double ReplanSeconds = 1.0;
    private const double GiveUpSeconds = 15.0;
    private const double HoldSeconds = 90.0;    // moving back after an overtake
    private const double OffGraceSeconds = 1.0; // covers the hold re-indicating

    private float original, lastSet, baseSpeed, limitAtStart;
    private double startedAt, plannedAt, offSince = -1;
    private bool waitForOff = false;

    public bool Active { get; private set; }
    public float Original => original;

    /// <summary>The fastest it may set: 15 km/h over yours, at most 10 over the limit.</summary>
    public float Ceiling { get; private set; }

    /// <param name="holding">
    ///  Moving back after an overtake: follow pace (m/s, from MergePlanner.Return; 0 for none)
    ///  instead of choose, even below your set speed, and for longer.
    /// </param>
    /// <returns>What happened, and the new set speed to write for Adjust and Restore.</returns>
    public (MergeResult Result, float SetSpeed) Step(double now, int side, bool blocked, bool allowed,
        float setSpeed, float speedLimit, float speed, Func<float, float> choose,
        bool holding = false, float pace = 0f)
    {
        if (side != 0) offSince = -1;
        else if (offSince < 0) offSince = now;
        bool signalOff = side == 0 && now - offSince >= OffGraceSeconds;

        if (!Active)
        {
            if (signalOff) waitForOff = false;
            // Still getting up to your set speed, as on a slip road: leave the throttle alone.
            bool wanted = holding ? pace > 0f : blocked;
            if (waitForOff || side == 0 || !wanted || !allowed || speed < MinSpeed || (!holding && speed < setSpeed - 3f))
                return (MergeResult.Nothing, setSpeed);

            Active = true;
            original = lastSet = setSpeed;
            limitAtStart = speedLimit;
            baseSpeed = Math.Min(speed, setSpeed);
            // Holding, your set speed may be far above what you are doing, so go by that instead.
            float from = holding ? baseSpeed : original;
            Ceiling = speedLimit > 0f ? Math.Max(from, Math.Min(from + 15f / 3.6f, speedLimit + 10f / 3.6f))
                                      : from + 15f / 3.6f;
            startedAt = now;
            plannedAt = now;
            return Set(holding ? Math.Max(pace, MergePlanner.MinTarget) : choose(baseSpeed));
        }

        if (MathF.Abs(setSpeed - lastSet) > 0.01f)
        {
            Active = false;
            waitForOff = true;
            if (speedLimit == limitAtStart)
                return (MergeResult.Overridden, setSpeed); // you changed it, keep yours

            // The new limit was applied on top of our reduction, add it back.
            float restored = Math.Min(setSpeed + (original - lastSet), Math.Max(original, speedLimit));
            // Take our extra off again if we had raised it, never lower it for having slowed.
            return (MergeResult.Restore, lastSet > original ? restored : Math.Max(restored, setSpeed));
        }

        if (signalOff || !allowed || now - startedAt > (holding ? HoldSeconds : GiveUpSeconds))
        {
            waitForOff = !signalOff;
            return Stop();
        }

        // Once the lane is clear, hold this speed while the truck moves over.
        if (now - plannedAt >= ReplanSeconds)
        {
            if (holding && pace > 0f) { plannedAt = now; return Set(Math.Max(pace, MergePlanner.MinTarget)); }
            if (!holding && blocked) { plannedAt = now; return Set(choose(baseSpeed)); }
        }
        return (MergeResult.Nothing, setSpeed);
    }

    /// <summary>Gives the set speed back, if we still hold it.</summary>
    public (MergeResult Result, float SetSpeed) Stop()
    {
        if (!Active) return (MergeResult.Nothing, 0f);
        Active = false;
        return lastSet == original ? (MergeResult.Nothing, original) : (MergeResult.Restore, original);
    }

    private (MergeResult, float) Set(float target)
    {
        float value = Math.Min(Ceiling, target);
        if (MathF.Abs(value - lastSet) <= 0.01f) return (MergeResult.Nothing, lastSet);
        lastSet = value;
        return (MergeResult.Adjust, value);
    }
}
