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

    /// <summary>The lane you are on belongs to the other direction, as far as the traffic has shown.</summary>
    public bool Against { get; private init; }

    /// <summary>With a turn asked for: metres along this line to where it leaves your road. Null: no such road.</summary>
    public float? Exit { get; private init; }

    /// <summary>The same line from another start, or blended: keeps where it turns off.</summary>
    private LanePath With(float? exit) => new(Points.ToList()) { Against = Against, Exit = exit };

    /// <returns>Null when you are not following a lane: crossing a line, turning off, or unmapped.</returns>
    /// <param name="prefer">Your indicator: -1 left, +1 right. At a fork, the branch that way; 0 the straightest.</param>
    /// <param name="gps">The game's GPS route ahead, if known. At a fork it decides, over the indicator.</param>
    /// <param name="change">With the route gone: move into the lane on this side (-1 left, +1 right), over <paramref name="over"/> metres.</param>
    public static LanePath? Follow(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, float reach, int prefer = 0,
                                   IReadOnlyList<Vector3>? gps = null, int change = 0, float over = 10f, Func<Vector3[], int>? way = null)
    {
        var own = FollowOne(lanes, front, forward, reach, prefer, gps, way);
        if (own == null || change == 0) return own;

        // The lane beside, on the indicator's side: 3 to 4.5 m across.
        Vector2 h = Vector2.Normalize(Flat(forward));
        var right = new Vector3(-h.Y, 0, h.X);
        LanePath? side = null;
        foreach (float across in new[] { 3.5f, 3f, 4f, 4.5f })
        {
            var p = FollowOne(lanes, front + right * (change * across), forward, reach, prefer, gps, way);
            if (p == null || p.Against) continue;
            float off = Vector2.Dot(Flat(p.Points[0]) - Flat(own.Points[0]), new Vector2(right.X, right.Z)) * change;
            if (off > 2.2f) { side = p; break; }
        }
        if (side == null) return own;
        // With the GPS known, only move over if that is where the GPS goes.
        if (gps is { Count: > 1 } && ToLine(gps, side.Points[^1]) > ToLine(gps, own.Points[^1]) - 2f) return own;
        return Blend(own, side, MathF.Max(over, 5f));
    }

    /// <summary>
    ///  The nearest lane going your way, from beside it: off the road, between two lanes, or pointing up to 40 degrees away from it.
    ///  For bringing the truck back; <see cref="Follow"/> only knows the lane you are in.
    /// </summary>
    /// <param name="free">Whether you can get from here to there: no rail in between.</param>
    public static LanePath? Nearest(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, float reach, float within,
                                    IReadOnlyList<Vector3>? gps = null, Func<Vector3[], int>? way = null, Func<Vector3, bool>? free = null)
    {
        Vector2 h = Vector2.Normalize(Flat(forward)), p = Flat(front);
        var found = new List<(float Score, Vector3 At, Vector2 Way)>();
        foreach (var lane in lanes)
        {
            int legal = way?.Invoke(lane) ?? 0;
            (float Score, Vector3 At, Vector2 Way)? best = null;
            for (int i = 0; i + 1 < lane.Length; i++)
            {
                if (MathF.Abs(lane[i].Y - front.Y) > MaxHeight) continue;
                Vector2 a = Flat(lane[i]), step = Flat(lane[i + 1]) - a;
                float length = step.Length();
                if (length < 0.05f) continue;
                float aligned = Vector2.Dot(step / length, h);
                if (MathF.Abs(aligned) < 0.77f || (legal != 0 && legal > 0 != aligned > 0f)) continue;
                float t = Math.Clamp(Vector2.Dot(p - a, step) / (length * length), 0f, 1f), away = Vector2.Distance(p, a + step * t);
                float score = away + (1f - MathF.Abs(aligned)) * 8f;
                if (away <= within && (best == null || score < best.Value.Score)) best = (score, Vector3.Lerp(lane[i], lane[i + 1], t), step / length * MathF.Sign(aligned));
            }
            if (best is { } b) found.Add(b);
        }
        foreach (var (_, at, dir) in found.OrderBy(f => f.Score).Take(6))
        {
            if (free != null && !free(at)) continue;
            if (FollowOne(lanes, at, new Vector3(dir.X, 0, dir.Y), reach, 0, gps, way) is { Against: false } path) return path;
        }
        return null;
    }

    /// <summary>A line of points as a way to follow.</summary>
    public static LanePath? Along(IEnumerable<Vector3> points)
    {
        var list = points.ToList();
        return list.Count > 1 ? new LanePath(list) : null;
    }

    /// <summary>The same way, shifted: metres to the right as a function of metres ahead.</summary>
    public LanePath Shifted(Func<float, float> right)
    {
        var points = new List<Vector3>();
        float length = MathF.Min(Length(this), 300f);     // further ahead nobody looks, and every point is a walk along the line
        for (float d = 0f; d <= length; d += d < 60f ? 1.5f : 5f)
        {
            var (p, way) = At(d);
            p += new Vector2(-way.Y, way.X) * right(d);
            points.Add(new Vector3(p.X, HeightAt(d), p.Y));
        }
        return new LanePath(points.Count > 1 ? points : Points.ToList()) { Against = Against };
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
                                       IReadOnlyList<Vector3>? gps, Func<Vector3[], int>? way = null, int turn = 0, float within = 0f)
    {
        Vector2 heading = Vector2.Normalize(Flat(forward));
        Vector3[]? best = null;
        bool turned = false;    // best runs against its own points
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
                best = lane;
                turned = aligned < 0;
                segment = aligned > 0 ? i : lane.Length - 2 - i;
                start = Vector3.Lerp(lane[i], lane[i + 1], along);
            }
        }
        if (best == null) return null;
        Vector3[] first = best;
        // On the other direction's lane yourself (passing, or gone wrong): then its rules say nothing about where you go.
        int mine = way?.Invoke(first) ?? 0;
        bool against = mine != 0 && mine > 0 == turned;
        if (against) way = null;
        if (turned) best = best.Reverse().ToArray();
        float? exit = null;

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

        var used = new HashSet<Vector3[]> { first };
        Vector2 own = Vector2.Normalize(Flat(best[segment + 1]) - Flat(best[segment]));
        while (total < reach)
        {
            Vector3 end = points[^1];
            Vector2 going = points.Count > 1 ? Vector2.Normalize(Flat(end) - Flat(points[^2])) : own;
            Vector3[]? next = null;
            bool backwards = false;
            var branches = Next(lanes, used, end, going, way);
            if (branches.Count > 0)
            {
                // A road of your own choosing: the first one leaving on that side.
                if (turn != 0 && exit == null && total <= within && TurnOff(lanes, used, branches, end, turn, way) is { } off)
                {
                    (next, backwards) = (off.Lane, off.Back);
                    exit = total;
                }
                // The GPS knows where you are going: the branch that leads along it. Judged by where each gets to in 120 m, not
                // by where this one piece ends (19-21 Dec: in 24 of 91 recordings the green line left the purple one within 150 m).
                else if (gps is { Count: > 1 } && exit == null && branches.Count > 1 && AlongGps(lanes, used, branches, end, gps, way) is { } known)
                    (next, backwards) = (known.Lane, known.Back);
                else if (prefer != 0 && exit == null)
                {
                    var b = branches.MaxBy(x => 1f + prefer * x.Right);   // most towards your indicator
                    (next, backwards) = (b.Lane, b.Back);
                }
                else
                {
                    var b = branches.MaxBy(x => x.Straight);
                    if (b.Straight > 0.8f || exit != null || (turn != 0 && branches.Count == 1)) (next, backwards) = (b.Lane, b.Back);
                }
            }
            if (next == null) break;
            used.Add(next);
            foreach (var p in backwards ? next.Reverse() : next)
                if (Vector2.Dot(Flat(p) - Flat(end), going) > 0f) Add(p);
            if (points[^1] == end) break;
        }
        return new LanePath(points) { Against = against, Exit = exit };
    }

    private readonly record struct Branch(Vector3[] Lane, bool Back, float Straight, float Right);

    // Which lanes start or end where, on a grid: made once for each set of lanes, and that lasts 40 m of driving.
    // Looking through all of them at every joint took 75 ms at the filling station.
    private sealed class Index { public int Count; public Dictionary<(int, int), List<(Vector3[] Lane, int Back)>> Cells = new(); }
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<object, Index> indexes = new();
    private static (int, int) Cell(Vector3 p) => ((int)MathF.Floor(p.X / 2f), (int)MathF.Floor(p.Z / 2f));

    private static Dictionary<(int, int), List<(Vector3[] Lane, int Back)>> EndsOf(IReadOnlyList<Vector3[]> lanes)
    {
        if (indexes.TryGetValue(lanes, out var known) && known.Count == lanes.Count) return known.Cells;
        var made = new Index { Count = lanes.Count };
        foreach (var lane in lanes)
        {
            if (lane.Length < 2) continue;
            for (int back = 0; back < 2; back++)
            {
                var cell = Cell(back == 0 ? lane[0] : lane[^1]);
                if (!made.Cells.TryGetValue(cell, out var list)) made.Cells[cell] = list = new();
                list.Add((lane, back));
            }
        }
        indexes.AddOrUpdate(lanes, made);
        return made.Cells;
    }

    /// <summary>The map lanes carrying on from a lane's end, legal ones only as far as that is known.</summary>
    private static List<Branch> Next(IReadOnlyList<Vector3[]> lanes, HashSet<Vector3[]> used, Vector3 end, Vector2 going, Func<Vector3[], int>? way)
    {
        var branches = new List<Branch>();
        var ends = EndsOf(lanes);
        var (cx, cz) = Cell(end);
        for (int ix = cx - 1; ix <= cx + 1; ix++)
        for (int iz = cz - 1; iz <= cz + 1; iz++)
        {
            if (!ends.TryGetValue((ix, iz), out var here)) continue;
            foreach (var (lane, back) in here)
            {
                if (used.Contains(lane)) continue;
                Vector3 head = back == 0 ? lane[0] : lane[^1];
                if (Vector2.DistanceSquared(Flat(head), Flat(end)) > Joined * Joined || MathF.Abs(head.Y - end.Y) > MaxHeight) continue;
                if ((way?.Invoke(lane) ?? 0) is var legal && legal != 0 && legal > 0 == (back == 1)) continue; // the other direction's
                // Judge by a few metres in, where branches have started to part.
                Vector3 further = back == 0 ? lane[Math.Min(3, lane.Length - 1)] : lane[Math.Max(lane.Length - 4, 0)];
                Vector2 dir = Vector2.Normalize(Flat(further) - Flat(head));
                float straight = Vector2.Dot(dir, going);
                if (straight > 0.3f) branches.Add(new Branch(lane, back == 1, straight, going.X * dir.Y - going.Y * dir.X));
            }
        }
        return branches;
    }

    private const float Far = 120f, SameRoad = 5.5f;

    private static Branch? AlongGps(IReadOnlyList<Vector3[]> lanes, HashSet<Vector3[]> used, List<Branch> branches, Vector3 end,
                                    IReadOnlyList<Vector3> gps, Func<Vector3[], int>? way)
    {
        float from = Progress(gps, end);
        var ranked = branches.Select(b => (B: b, Off: Away(lanes, used, b, gps, from, way))).ToList();
        float best = ranked.Min(r => r.Off);
        if (best > 25f) return null;                                     // none of them is on it
        // Lanes of the same road end up a lane apart: of those, the one that carries straight on.
        var good = ranked.Where(r => r.Off <= best + SameRoad).ToList();
        if (good.Count == ranked.Count) return null;                     // it cannot tell them apart
        return good.MaxBy(r => r.B.Straight).B;
    }

    /// <summary>
    ///  How far off the GPS a branch gets you in 120 m, by the best way on, each lane tried once. A dead end counts
    ///  against it, and so does ending up beside the line further back: that is a U-turn.
    /// </summary>
    private static float Away(IReadOnlyList<Vector3[]> lanes, HashSet<Vector3[]> used, Branch first, IReadOnlyList<Vector3> gps,
                              float from, Func<Vector3[], int>? way)
    {
        float Off(Vector3 p, float done) => ToLine(gps, p) + (Far - done) * 0.15f + (Progress(gps, p) < from + 0.4f * done - 5f ? 20f : 0f);
        var tried = new HashSet<Vector3[]>(used);
        var open = new PriorityQueue<Branch, float>();
        open.Enqueue(first, 0f);
        float best = float.MaxValue;
        for (int n = 0; n < 60 && open.TryDequeue(out var b, out float done); n++)
        {
            if (!tried.Add(b.Lane)) continue;
            Vector3 at = b.Back ? b.Lane[^1] : b.Lane[0], prev = at;
            bool there = false;
            for (int i = 1; i < b.Lane.Length && !there; i++)
            {
                Vector3 p = b.Back ? b.Lane[b.Lane.Length - 1 - i] : b.Lane[i];
                float step = Vector2.Distance(Flat(p), Flat(at));
                if (step < 0.05f) continue;
                if (done + step >= Far)
                {
                    best = MathF.Min(best, Off(Vector3.Lerp(at, p, (Far - done) / step), Far));
                    there = true;
                }
                (prev, at) = (at, p);
                done += step;
            }
            if (there) continue;
            var next = at == prev ? new() : Next(lanes, tried, at, Vector2.Normalize(Flat(at) - Flat(prev)), way);
            if (next.Count == 0) best = MathF.Min(best, Off(at, done));
            foreach (var x in next) open.Enqueue(x, done);
        }
        return best;
    }

    /// <summary>Metres along a line to the spot nearest a point.</summary>
    private static float Progress(IReadOnlyList<Vector3> line, Vector3 point)
    {
        Vector2 p = Flat(point);
        float best = float.MaxValue, at = 0f, gone = 0f;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector2 a = Flat(line[i]), ab = Flat(line[i + 1]) - a;
            float len = ab.Length(), t = len < 0.1f ? 0f : Math.Clamp(Vector2.Dot(p - a, ab) / (len * len), 0f, 1f);
            float d = Vector2.Distance(p, a + ab * t);
            if (d < best) (best, at) = (d, gone + t * len);
            gone += len;
        }
        return at;
    }

    /// <summary>
    ///  The branch that leaves the road on the side asked for: 50 m on it points 15 degrees or more that way, or lies
    ///  6 m aside of where the road itself goes. Null: none does here.
    /// </summary>
    private static Branch? TurnOff(IReadOnlyList<Vector3[]> lanes, HashSet<Vector3[]> used, List<Branch> branches, Vector3 end, int side, Func<Vector3[], int>? way)
    {
        // One way on: a lane that itself turns off, if it does so sharply and at once (a road may just bend).
        var ends = branches.Select(b => (B: b, To: Ahead(lanes, used, b, way, 50f))).ToList();
        var main = ends.MaxBy(e => e.B.Straight);
        Vector2 going = main.To.Way, right = new(-going.Y, going.X);
        float own = Turned(main.B, going) * side;
        Branch? best = null;
        float least = float.MaxValue;
        foreach (var e in ends)
        {
            if (e.B == main.B) continue;
            float angle = Turned(e.B, e.To.Way) * side - own, aside = Vector2.Dot(e.To.At - main.To.At, right) * side;
            if ((angle > 0.26f || (aside > 6f && angle > -0.1f)) && angle < least) (best, least) = (e.B, angle);
        }
        if (best != null) return best;
        return own > (branches.Count > 1 ? 0.6f : 0.9f) && Long(main.B.Lane) < 60f ? main.B : null;
    }

    private static float Long(Vector3[] lane)
    {
        float total = 0f;
        for (int i = 0; i + 1 < lane.Length; i++) total += Vector2.Distance(Flat(lane[i]), Flat(lane[i + 1]));
        return total;
    }

    private static float Turned(Branch b, Vector2 way)
    {
        Vector2 from = b.Back ? Flat(b.Lane[^2]) - Flat(b.Lane[^1]) : Flat(b.Lane[1]) - Flat(b.Lane[0]);
        return MathF.Atan2(from.X * way.Y - from.Y * way.X, Vector2.Dot(from, way));
    }

    /// <summary>Where a branch has got to after some metres, carrying straight on, and which way it points there.</summary>
    private static (Vector2 At, Vector2 Way) Ahead(IReadOnlyList<Vector3[]> lanes, HashSet<Vector3[]> used, Branch b, Func<Vector3[], int>? way, float metres)
    {
        var gone = new HashSet<Vector3[]>(used);
        Vector2 at = Flat(b.Back ? b.Lane[^1] : b.Lane[0]), dir = default;
        for (int piece = 0; piece < 10; piece++)
        {
            gone.Add(b.Lane);
            Vector3 p = default;
            for (int i = 1; i < b.Lane.Length; i++)
            {
                p = b.Back ? b.Lane[b.Lane.Length - 1 - i] : b.Lane[i];
                Vector2 d = Flat(p) - at;
                float step = d.Length();
                if (step < 0.05f) continue;
                dir = d / step;
                if (step >= metres) return (at + dir * metres, dir);
                metres -= step;
                at = Flat(p);
            }
            var next = Next(lanes, gone, p, dir, way);
            if (next.Count == 0) break;
            b = next.MaxBy(n => n.Straight);
        }
        return (at + dir * metres, dir);
    }

    /// <summary>
    ///  Your lane, and off it at the first road on the side asked for within so many metres. From the lane beside, if
    ///  only that one leads there (an off-ramp from the second lane): then the line moves over first, one lane at a time.
    ///  Null when there is no such road.
    /// </summary>
    public static (LanePath Path, int Lanes)? Turning(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, float reach, int side,
                                                      float within, float over, Func<Vector3[], int>? way = null)
    {
        var own = FollowOne(lanes, front, forward, reach, 0, null, way, side, within);
        if (own == null || own.Against) return null;
        if (own.Exit != null) return (own, 0);

        Vector2 h = Vector2.Normalize(Flat(forward));
        var right = new Vector3(-h.Y, 0, h.X);
        LanePath? beside = null;
        float at = 0f;
        for (int k = 1; k <= 3; k++)
        {
            LanePath? p = null;
            float off = 0f;
            foreach (float across in new[] { 3.5f, 4.2f, 3f, 5f })
            {
                p = FollowOne(lanes, front + right * (side * (at + across)), forward, reach, 0, null, way, side, within);
                if (p == null || p.Against) { p = null; continue; }
                off = Vector2.Dot(Flat(p.Points[0]) - Flat(own.Points[0]), new Vector2(right.X, right.Z)) * side;
                if (off > at + 2.2f) break;
                p = null;
            }
            if (p == null) return null;
            beside ??= p;
            at = off;
            if (p.Exit is not { } exit) continue;
            if (exit < over * k + 10f) return null;                       // no room to get over there first
            return (Blend(own, beside, over).With(k == 1 ? exit : null), k);
        }
        return null;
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
