using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  The lane you are driving in, followed forward through the map's lane lines. Lets the
///  collision watch tell your lane from the next one, or the far side of a guard rail,
///  also in a bend.
/// </summary>
public class LanePath
{
    private const float OnLane = 1.4f;       // further from a lane line than this, you are not following it
    private const float Joined = 1.8f;       // lane pieces this close end to end carry on
    private const float MaxHeight = 3f;

    public IReadOnlyList<Vector3> Points { get; }

    private LanePath(List<Vector3> points) => Points = points;

    /// <returns>Null when you are not following a lane: crossing a line, turning off, or unmapped.</returns>
    /// <param name="prefer">Your indicator: -1 left, +1 right. At a fork, the branch that way; 0 the straightest.</param>
    /// <param name="gps">The game's GPS route ahead, if known. At a fork it decides, over the indicator.</param>
    /// <param name="change">With the route gone: move into the lane on this side (-1 left, +1 right), over <paramref name="over"/> metres.</param>
    public static LanePath? Follow(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, float reach, int prefer = 0,
                                   IReadOnlyList<Vector3>? gps = null, int change = 0, float over = 10f)
    {
        var own = FollowOne(lanes, front, forward, reach, prefer, gps);
        if (own == null || change == 0) return own;

        // The lane beside, on the indicator's side: 3 to 4.5 m across.
        Vector2 h = Vector2.Normalize(Flat(forward));
        var right = new Vector3(-h.Y, 0, h.X);
        LanePath? side = null;
        foreach (float across in new[] { 3.5f, 3f, 4f, 4.5f })
        {
            var p = FollowOne(lanes, front + right * (change * across), forward, reach, prefer, gps);
            if (p == null) continue;
            float off = Vector2.Dot(Flat(p.Points[0]) - Flat(own.Points[0]), new Vector2(right.X, right.Z)) * change;
            if (off > 2.2f) { side = p; break; }
        }
        if (side == null) return own;
        // With the GPS known, only move over if that is where the GPS goes.
        if (gps is { Count: > 1 } && ToLine(gps, side.Points[^1]) > ToLine(gps, own.Points[^1]) - 2f) return own;
        return Blend(own, side, MathF.Max(over, 5f));
    }

    /// <summary>From one lane into the other over <paramref name="over"/> metres, smoothly.</summary>
    private static LanePath Blend(LanePath from, LanePath to, float over)
    {
        var points = new List<Vector3>();
        float length = MathF.Min(Length(from), Length(to));
        for (float d = 0f; d <= length; d += d < over + 5f ? 1f : 5f)
        {
            float t = Math.Clamp(d / over, 0f, 1f);
            t = t * t * (3f - 2f * t);
            var (a, _) = from.At(d);
            var (b, _) = to.At(d);
            Vector2 q = Vector2.Lerp(a, b, t);
            float y = float.Lerp(from.HeightAt(d), to.HeightAt(d), t);
            points.Add(new Vector3(q.X, y, q.Y));
        }
        return new LanePath(points.Count > 1 ? points : from.Points.ToList());
    }

    private static float Length(LanePath p)
    {
        float total = 0f;
        for (int i = 0; i + 1 < p.Points.Count; i++) total += Vector2.Distance(Flat(p.Points[i]), Flat(p.Points[i + 1]));
        return total;
    }

    /// <summary>Flat distance from a point to a polyline.</summary>
    public static float ToLine(IReadOnlyList<Vector3> line, Vector3 point)
    {
        Vector2 p = Flat(point);
        float best = float.MaxValue;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector2 a = Flat(line[i]), ab = Flat(line[i + 1]) - a;
            float t = ab.LengthSquared() < 0.01f ? 0f : Math.Clamp(Vector2.Dot(p - a, ab) / ab.LengthSquared(), 0f, 1f);
            best = MathF.Min(best, Vector2.Distance(p, a + ab * t));
        }
        return best;
    }

    private static LanePath? FollowOne(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, float reach, int prefer,
                                       IReadOnlyList<Vector3>? gps)
    {
        Vector2 heading = Vector2.Normalize(Flat(forward));
        Vector3[]? best = null;
        int segment = 0;
        float score = float.MaxValue;
        Vector3 start = default;

        foreach (var lane in lanes)
        {
            for (int i = 0; i < lane.Length - 1; i++)
            {
                if (MathF.Abs(lane[i].Y - front.Y) > MaxHeight) continue;
                Vector2 a = Flat(lane[i]), step = Flat(lane[i + 1]) - a;
                float length = step.Length();
                if (length < 0.05f) continue;

                float along = Math.Clamp(Vector2.Dot(Flat(front) - a, step) / (length * length), 0f, 1f);
                float away = Vector2.Distance(Flat(front), a + step * along);
                float aligned = Vector2.Dot(step / length, heading);
                if (away > OnLane || MathF.Abs(aligned) < 0.97f) continue;

                float value = away + (1f - MathF.Abs(aligned)) * 30f;
                if (value >= score) continue;
                score = value;
                best = aligned > 0 ? lane : lane.Reverse().ToArray();
                segment = aligned > 0 ? i : lane.Length - 2 - i;
                start = Vector3.Lerp(lane[i], lane[i + 1], along);
            }
        }
        if (best == null) return null;

        var points = new List<Vector3> { start };
        float total = 0f;
        void Add(Vector3 p)
        {
            float d = Vector2.Distance(Flat(points[^1]), Flat(p));
            if (d < 0.3f) return;
            // Some map pieces give a point at a wrong height (the line went up a wall): keep it on the road.
            if (MathF.Abs(p.Y - points[^1].Y) > 0.15f * d + 0.3f) p.Y = points[^1].Y;
            total += d;
            points.Add(p);
        }
        for (int i = segment + 1; i < best.Length; i++) Add(best[i]);

        var used = new HashSet<Vector3[]> { best };
        Vector2 own = Vector2.Normalize(Flat(best[segment + 1]) - Flat(best[segment]));
        while (total < reach)
        {
            Vector3 end = points[^1];
            Vector2 going = points.Count > 1 ? Vector2.Normalize(Flat(end) - Flat(points[^2])) : own;
            Vector3[]? next = null;
            bool backwards = false;
            float straightest = prefer != 0 || gps is { Count: > 1 } ? 0.3f : 0.8f; // a turning branch may be taken
            var branches = new List<(Vector3[] Lane, bool Back, float Straight)>();
            foreach (var lane in lanes)
            {
                if (lane.Length < 2 || used.Contains(lane)) continue;
                for (int way = 0; way < 2; way++)
                {
                    Vector3 head = way == 0 ? lane[0] : lane[^1];
                    if (Vector2.DistanceSquared(Flat(head), Flat(end)) > Joined * Joined || MathF.Abs(head.Y - end.Y) > MaxHeight) continue;
                    // Judge by a few metres in, where branches have started to part.
                    Vector3 further = way == 0 ? lane[Math.Min(3, lane.Length - 1)] : lane[Math.Max(lane.Length - 4, 0)];
                    Vector2 dir = Vector2.Normalize(Flat(further) - Flat(head));
                    float straight = Vector2.Dot(dir, going);
                    if (prefer != 0 && straight > 0.3f)
                    {
                        float turn = going.X * dir.Y - going.Y * dir.X; // right positive
                        straight = 1f + prefer * turn;                  // most towards your indicator wins
                    }
                    if (Vector2.Dot(dir, going) > 0.3f) branches.Add((lane, way == 1, Vector2.Dot(dir, going)));
                    if (straight <= straightest) continue;
                    (straightest, next, backwards) = (straight, lane, way == 1);
                }
            }
            // The GPS knows where you are going: the branch whose far end is on it, when that is clear.
            if (gps is { Count: > 1 } && branches.Count > 1)
            {
                var ranked = branches.Select(b => (b, Off: ToLine(gps, b.Back ? b.Lane[0] : b.Lane[^1]))).OrderBy(r => r.Off).ToList();
                if (ranked[0].Off < 15f && ranked[1].Off > ranked[0].Off + 2f)
                    (next, backwards) = (ranked[0].b.Lane, ranked[0].b.Back);
                else if (prefer == 0)
                {
                    // Not clear: the straightest, as without a GPS.
                    var s = branches.MaxBy(b => b.Straight);
                    (next, backwards) = s.Straight > 0.8f ? (s.Lane, s.Back) : (null, false);
                }
            }
            if (next == null) break;
            used.Add(next);
            foreach (var p in backwards ? next.Reverse() : next)
                if (Vector2.Dot(Flat(p) - Flat(end), going) > 0f) Add(p);
            if (points[^1] == end) break;
        }
        return new LanePath(points);
    }

    /// <summary>
    ///  Where a position is relative to your lane: metres along it, metres to the right of
    ///  it, and the lane's direction there. Null if it is beyond the part we know.
    /// </summary>
    public (float Along, float Side, Vector2 Direction)? Locate(Vector3 position)
    {
        Vector2 p = Flat(position);
        (float, float, Vector2)? found = null;
        float nearest = float.MaxValue, travelled = 0f;
        for (int i = 0; i < Points.Count - 1; i++)
        {
            Vector2 a = Flat(Points[i]), step = Flat(Points[i + 1]) - a;
            float length = step.Length();
            if (length < 0.05f) continue;

            Vector2 direction = step / length;
            float t = Vector2.Dot(p - a, direction);
            float clamped = Math.Clamp(t, 0f, length);
            float away = Vector2.Distance(p, a + direction * clamped);
            bool pastEnd = i == Points.Count - 2 && t > length + 5f;
            if (away < nearest)
            {
                nearest = away;
                found = pastEnd ? null
                    : (travelled + clamped, Vector2.Dot(p - a, new Vector2(-direction.Y, direction.X)), direction);
            }
            travelled += length;
        }
        return found;
    }

    /// <summary>The road's height this far along it, keeping its slope past the end.</summary>
    public float HeightAt(float distance)
    {
        float slope = 0f;
        for (int i = 0; i < Points.Count - 1; i++)
        {
            float length = Vector2.Distance(Flat(Points[i]), Flat(Points[i + 1]));
            if (length < 0.05f) continue;
            slope = (Points[i + 1].Y - Points[i].Y) / length;
            if (distance <= length) return Points[i].Y + slope * distance;
            distance -= length;
        }
        return Points[^1].Y + slope * distance;
    }

    /// <summary>On a bridge above your lane or in an underpass below it.</summary>
    public bool OtherLevel(Vector3 position) =>
        Locate(position) is { } spot && MathF.Abs(HeightAt(spot.Along) - position.Y) > 3.5f;

    /// <summary>Where you are after driving this far along it, carrying straight on past the end.</summary>
    public (Vector2 Position, Vector2 Direction) At(float distance)
    {
        Vector2 direction = Vector2.Zero;
        for (int i = 0; i < Points.Count - 1; i++)
        {
            Vector2 a = Flat(Points[i]), step = Flat(Points[i + 1]) - a;
            float length = step.Length();
            if (length < 0.05f) continue;
            direction = step / length;
            if (distance <= length) return (a + direction * distance, direction);
            distance -= length;
        }
        return (Flat(Points[^1]) + direction * distance, direction);
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
}
