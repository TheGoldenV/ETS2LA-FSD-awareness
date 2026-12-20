using System.Numerics;

namespace CrossTraffic;

/// <summary>How long passing a vehicle takes and how much road you cover doing it.</summary>
public readonly record struct Pass(bool Possible, float Seconds, float Metres);

/// <summary>A vehicle in your lane: metres from your front bumper to its tail and nose, and m/s.</summary>
public readonly record struct Ahead(float Rear, float Front, float Speed);

/// <summary>The space to pull back into, as metres ahead now, and whether you get there in time.</summary>
public readonly record struct Gap(bool Safe, float From, float To, float Seconds, float Metres, float Meet);

/// <summary>The unhurried helpers: easing off early, letting others in, judging an overtake.</summary>
public static class RoadHelp
{
    private const float InLane = 2.6f;

    private const float TooFar = 150f;   // beyond this cruise control has all the time it needs

    /// <summary>
    ///  Slow or stopped traffic in your lane, far enough off that a brush of the brake now
    ///  saves a hard stop later. Only the first vehicle ahead counts: whatever is beyond it
    ///  is that driver's business.
    /// </summary>
    public static (int Id, float Gap, float Brake)? Jam(LanePath lane, IEnumerable<Body> others, float speed)
    {
        if (speed < 14f) return null;
        (int Id, float Gap, float Speed)? first = null;
        foreach (var other in others)
        {
            if (lane.Locate(other.Position) is not { } spot || spot.Along < 1f || MathF.Abs(spot.Side) > InLane) continue;
            if (lane.OtherLevel(other.Position)) continue;
            float theirs = Vector2.Dot(Flat(other.Velocity), spot.Direction);
            if (theirs < -2f) continue; // oncoming is the emergency brake's business
            float gap = spot.Along - other.Length / 2;
            if (first == null || gap < first.Value.Gap) first = (other.Id, gap, theirs);
        }
        // A standing one is worth starting on a little further out.
        if (first is not { } car || car.Gap < 20f || car.Gap > (car.Speed < 3f ? 180f : TooFar)) return null;

        float closing = speed - car.Speed;
        if (closing < 8f) return null;
        float needed = closing * closing / (2f * (car.Gap - 15f)); // to match them 15 m short
        // A moving one is cruise control's to follow unless it takes real braking.
        if (needed < (car.Speed < 3f ? 0.7f : 1.5f)) return null;
        return (car.Id, car.Gap, Math.Clamp(needed / 6f, 0.1f, 0.35f));
    }

    /// <summary>
    ///  A vehicle whose road runs into your lane and would get there while you are passing
    ///  the join. Ones well behind your cab can slot in after you.
    /// </summary>
    public static Body? MergingIn(LanePath lane, Vector3 front, Vector3 forward, IEnumerable<Body> others,
                                  Func<Body, LanePath?> theirLane, float speed, float rigLength)
    {
        if (speed < 8f) return null;
        foreach (var other in others)
        {
            float theirs = Flat(other.Velocity).Length();
            if (theirs < 5f || Vector3.Dot(other.Position - front, forward) < -rigLength / 2) continue;
            if (lane.OtherLevel(other.Position)) continue;
            if (lane.Locate(other.Position) is not { } spot || MathF.Abs(spot.Side) is < InLane or > 12f) continue;
            if (Vector2.Dot(Flat(other.Velocity) / theirs, spot.Direction) < 0.8f) continue;
            if (theirLane(other) is not { Points.Count: > 1 } path) continue;

            for (float d = 5f; d <= 150f; d += 5f)
            {
                Vector2 p = path.At(d).Position;
                if (lane.Locate(new Vector3(p.X, other.Position.Y, p.Y)) is not { } join) break;
                if (MathF.Abs(join.Side) > 1.5f) continue;

                float arrive = d / theirs, mineIn = join.Along / speed, mineOut = (join.Along + rigLength) / speed;
                if (join.Along > 0f && arrive > mineIn - 1.5f && arrive < mineOut + 1f) return other;
                break;
            }
        }
        return null;
    }

    /// <summary>
    ///  Getting your whole rig past a vehicle and clear of it, gaining speed as a loaded
    ///  truck does and staying within the limit.
    /// </summary>
    public static Pass Overtake(float gap, float theirLength, float rigLength, float speed, float theirSpeed, float limit,
                                float clear = 15f, bool bobtail = false)
    {
        // A tractor on its own picks up speed far better than a loaded rig.
        float gain = bobtail ? 0.12f : 0.04f; // m/s every tenth of a second
        if (bobtail) clear = MathF.Min(clear, 10f);
        float top = limit > 0f ? MathF.Max(limit + (bobtail ? 3f : 0f), speed) : speed + 6f;
        if (top - theirSpeed < 1.5f) return new Pass(false, 0f, 0f);

        float need = gap + theirLength + rigLength + clear;
        float v = speed, covered = 0f, gained = 0f;
        for (int step = 1; step <= 600; step++)
        {
            v = MathF.Min(top, v + gain);
            covered += v * 0.1f;
            gained += (v - theirSpeed) * 0.1f;
            if (gained >= need) return new Pass(true, step * 0.1f, covered);
        }
        return new Pass(false, 0f, 0f);
    }

    /// <summary>
    ///  The first space in the line ahead that your rig fits, and whether you can be in it
    ///  3 s before the oncoming vehicle arrives. Later spaces only take longer.
    /// </summary>
    /// <param name="oncoming">Metres to the nearest oncoming vehicle, float.MaxValue if none seen.</param>
    public static Gap? FindGap(IEnumerable<Ahead> cars, float rigLength, float speed, float limit,
                               float oncoming, float oncomingSpeed, bool bobtail = false)
    {
        var line = cars.OrderBy(c => c.Rear).ToList();
        if (line.Count == 0 || line[0].Rear > 80f) return null; // nothing to overtake

        for (int i = 0; i < line.Count; i++)
        {
            Ahead car = line[i];
            bool last = i == line.Count - 1;
            float room = last ? float.MaxValue : line[i + 1].Rear - car.Front;
            if (room < rigLength + 16f) continue; // 8 m at each end

            Pass pass = Overtake(car.Rear, car.Front - car.Rear, rigLength, speed, car.Speed, limit, last ? 15f : 8f, bobtail);
            if (!pass.Possible) continue;

            float meet = oncoming == float.MaxValue ? float.MaxValue
                       : oncoming / (oncomingSpeed + pass.Metres / pass.Seconds);
            return new Gap(meet > pass.Seconds + (bobtail ? 2f : 3f), car.Front, car.Front + MathF.Min(room, rigLength + 20f),
                           pass.Seconds, pass.Metres, meet);
        }
        return null;
    }

    /// <summary>
    ///  How far left of your own lane you are on a two-way road, driving on the right, and the
    ///  point of that lane beside you. Half the truck is over the line at about 2 m. Null off
    ///  such a road.
    /// </summary>
    public static (float Left, Vector3 Home)? OverLine(IEnumerable<(Vector3[] Lane, Vector3[] Centre)> lanes,
                                                       Vector3 front, Vector3 forward)
    {
        Vector2 heading = Vector2.Normalize(Flat(forward)), right = new(-heading.Y, heading.X);
        (float, Vector3)? best = null;
        float nearest = 7f;
        foreach (var (lane, centre) in lanes)
        {
            for (int i = 0; i < lane.Length - 1; i++)
            {
                if (MathF.Abs(lane[i].Y - front.Y) > 3f) continue;
                Vector2 a = Flat(lane[i]), step = Flat(lane[i + 1]) - a;
                float length = step.Length();
                if (length < 0.05f || MathF.Abs(Vector2.Dot(step / length, heading)) < 0.95f) continue;

                float t = Vector2.Dot(Flat(front) - a, step) / (length * length);
                if (t < 0f || t > 1f) continue;
                // Your side of the road: its middle is to the left of the lane.
                if (Vector2.Dot(Flat(centre[i] - lane[i]), right) >= 0f) continue;

                Vector2 beside = a + step * t;
                float across = Vector2.Dot(Flat(front) - beside, right);
                if (MathF.Abs(across) >= nearest) continue;
                nearest = MathF.Abs(across);
                best = (-across, Vector3.Lerp(lane[i], lane[i + 1], t));
            }
        }
        return best;
    }

    /// <summary>
    ///  Whether your half of the road has a second lane, where passing needs no advice about
    ///  oncoming traffic.
    /// </summary>
    public static bool MoreLanesYourWay(IEnumerable<(Vector3[] Lane, Vector3[] Centre)> lanes,
                                        Vector3 front, Vector3 forward)
    {
        Vector2 heading = Vector2.Normalize(Flat(forward)), right = new(-heading.Y, heading.X);
        float least = float.MaxValue, most = float.MinValue;
        foreach (var (lane, centre) in lanes)
        {
            for (int i = 0; i < lane.Length - 1; i++)
            {
                if (MathF.Abs(lane[i].Y - front.Y) > 3f) continue;
                Vector2 a = Flat(lane[i]), step = Flat(lane[i + 1]) - a;
                float length = step.Length();
                if (length < 0.05f || MathF.Abs(Vector2.Dot(step / length, heading)) < 0.95f) continue;

                float t = Vector2.Dot(Flat(front) - a, step) / (length * length);
                if (t < 0f || t > 1f) continue;
                if (Vector2.Dot(Flat(centre[i] - lane[i]), right) >= 0f) continue; // the other half

                float across = Vector2.Dot(Flat(front) - (a + step * t), right);
                if (MathF.Abs(across) >= 9f) continue;
                (least, most) = (MathF.Min(least, across), MathF.Max(most, across));
            }
        }
        return most - least > 2.5f;
    }

    /// <summary>Opposite-direction traffic keeping out of your lane: nothing to alert you to.</summary>
    public static bool KeepsToItsSide(Body other, LanePath? mine, Vector3 forward)
    {
        Vector2 velocity = Flat(other.Velocity);
        if (velocity.LengthSquared() < 4f) return false;

        (float Along, float Side, Vector2 Direction)? spot = mine?.Locate(other.Position);
        Vector2 road = spot?.Direction ?? Vector2.Normalize(Flat(forward));
        if (Vector2.Dot(Vector2.Normalize(velocity), road) > -0.5f) return false;
        return !(spot is { } found && MathF.Abs(found.Side) <= 1.8f);
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
}
