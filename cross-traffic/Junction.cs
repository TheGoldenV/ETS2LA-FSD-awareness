using System.Numerics;

namespace CrossTraffic;

/// <summary>One movement through a junction, points in the direction of travel.</summary>
public record Lane(Vector3[] Points, int Priority);

/// <summary>A point on your planned route, with its distance from the truck along the route.</summary>
public readonly record struct RoutePoint(Vector3 Position, float Distance);

/// <param name="TurnRate">How fast its direction is swinging, radians per second.</param>
public readonly record struct Mover(int Id, Vector3 Position, Vector3 Velocity, float TurnRate = 0f);

public enum Verdict { Priority, GiveWay, Equal, Lights, EnterRoundabout, InRoundabout }

/// <param name="Spin">Which way traffic goes round: +1 turns +X towards +Z, -1 the other way.</param>
public record Ring(Vector3 Centre, float Radius, int Spin);
public enum Turn { Straight, Left, Right }
public enum From { Left, Right, Oncoming }

public record Crossing(float Entry, float Exit, Turn Turn, Verdict Verdict, int Ours, int Theirs, Vector3 Heading,
                       Vector3 Join = default, Ring? Ring = null, SignKind Sign = SignKind.None)
{
    /// <summary>What a sign says beats what the junction file says.</summary>
    public Crossing With(SignKind sign) => sign == SignKind.None ? this
        : this with { Sign = sign, Verdict = sign == SignKind.Priority ? Verdict.Priority : Verdict.GiveWay };

    /// <summary>Where the other road begins, if further in than the junction piece does.</summary>
    public float? Line { get; init; }
}

public readonly record struct Threat(From From, float Distance, float Seconds, bool Stopped = false, int Id = 0);

public static class Junction
{
    private const float Touching = 2.5f;      // lanes this close cross each other
    private const float HitRadius = 3.5f;     // a vehicle this close to your path is in it
    private const float OwnLane = 2.0f;
    private const float MaxHeight = 4f;
    private const float Moving = 1.5f;        // m/s
    private const float LookSeconds = 10f;

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
    private static Vector2 RightOf(Vector2 forward) => new(-forward.Y, forward.X);

    private static Vector2 DirectionAt(IReadOnlyList<RoutePoint> route, int i)
    {
        int a = Math.Max(0, i - 1), b = Math.Min(route.Count - 1, i + 1);
        Vector2 d = Flat(route[b].Position - route[a].Position);
        return d.LengthSquared() < 1e-6f ? Vector2.Zero : Vector2.Normalize(d);
    }

    private static float Distance(Vector3 a, Vector3 b) => Vector2.Distance(Flat(a), Flat(b));

    /// <summary>
    ///  Describes the junction your route runs through. Null if your route misses it
    ///  or nothing else crosses your path there.
    /// </summary>
    /// <param name="mine">Points of the lane you will drive through this junction.</param>
    public static Crossing? Analyze(IReadOnlyList<RoutePoint> route, IReadOnlyList<Vector3> mine,
                                    int myPriority, bool myLights, IReadOnlyList<Lane> lanes)
    {
        var span = new List<int>();
        for (int i = 0; i < route.Count; i++)
            if (mine.Any(p => Distance(p, route[i].Position) < 3f && MathF.Abs(p.Y - route[i].Position.Y) < MaxHeight))
                span.Add(i);
        if (span.Count < 2) return null;

        int first = span[0], last = span[^1];
        Vector2 heading = DirectionAt(route, first), exit = DirectionAt(route, last);
        float angle = MathF.Atan2(Vector2.Dot(exit, RightOf(heading)), Vector2.Dot(exit, heading));
        Turn turn = angle > 0.5f ? Turn.Right : angle < -0.5f ? Turn.Left : Turn.Straight;

        int theirs = -1;
        float line = float.MaxValue; // where the other road actually begins on your path
        foreach (var lane in lanes)
        {
            Vector2 start = Flat(lane.Points[1] - lane.Points[0]);
            bool myArm = Vector2.Dot(Vector2.Normalize(start), heading) > 0.94f
                         && Distance(lane.Points[0], route[first].Position) < 15f;
            if (myArm) continue;

            foreach (int i in span)
            {
                if (!lane.Points.Any(p => Distance(p, route[i].Position) < Touching)) continue;
                theirs = Math.Max(theirs, lane.Priority);
                line = MathF.Min(line, route[i].Distance);
                break;
            }
        }
        if (theirs < 0 && !myLights) return null;
        theirs = Math.Max(theirs, 0);

        Verdict verdict = myLights ? Verdict.Lights
                        : theirs > myPriority ? Verdict.GiveWay
                        : myPriority > theirs ? Verdict.Priority
                        : Verdict.Equal;

        return new Crossing(route[first].Distance, route[last].Distance, turn, verdict, myPriority, theirs,
                            new Vector3(heading.X, 0, heading.Y)) { Line = line == float.MaxValue ? null : line };
    }

    /// <summary>The soonest vehicle from each direction that will reach your path in the junction.</summary>
    public static Dictionary<From, Threat> CrossThreats(IReadOnlyList<RoutePoint> route, Crossing crossing,
                                                        IEnumerable<Mover> movers)
    {
        var path = route.Where(r => r.Distance >= crossing.Entry && r.Distance <= crossing.Exit).ToList();
        var result = new Dictionary<From, Threat>();
        Vector2 forward = Flat(crossing.Heading);
        var all = movers as IReadOnlyList<Mover> ?? movers.ToList();
        var standing = all.Where(m => Flat(m.Velocity).Length() < Moving).ToList();

        foreach (var mover in all)
        {
            Vector2 velocity = Flat(mover.Velocity);
            float speed = velocity.Length();
            if (speed < Moving) continue;

            float along = Vector2.Dot(velocity / speed, forward);
            if (along > 0.75f) continue; // going your way
            if (SharesYourRoad(route, mover.Position, velocity / speed)) continue;

            // Moving rightwards across you means it comes from the left.
            From from = along < -0.75f ? From.Oncoming
                      : Vector2.Dot(velocity, RightOf(forward)) > 0 ? From.Left : From.Right;
            // Oncoming traffic only crosses you when you turn across it.
            if (from == From.Oncoming && crossing.Turn != Turn.Left) continue;

            Vector3 p = mover.Position, v = mover.Velocity;
            float sin = MathF.Sin(mover.TurnRate * 0.2f), cos = MathF.Cos(mover.TurnRate * 0.2f);
            for (float t = 0; t <= LookSeconds; t += 0.2f, p += v * 0.2f)
            {
                // Keep following its bend for a few seconds.
                if (t > 0 && t < 4f) v = new Vector3(v.X * cos - v.Z * sin, v.Y, v.X * sin + v.Z * cos);
                if (!path.Any(r => Distance(p, r.Position) < HitRadius
                                   && MathF.Abs(p.Y - r.Position.Y) < MaxHeight))
                {
                    // Queued behind someone standing still, it is not coming.
                    if (standing.Any(s => s.Id != mover.Id && Distance(p, s.Position) < 2.5f
                                          && Vector2.Dot(Flat(s.Position - mover.Position), velocity) > 0f
                                          && Distance(s.Position, mover.Position) > 4f))
                        break;
                    continue;
                }

                if (!result.TryGetValue(from, out var best) || t < best.Seconds)
                    result[from] = new Threat(from, speed * t, t, Id: mover.Id);
                break;
            }
        }
        return result;
    }

    /// <summary>
    ///  The most urgent oncoming vehicle in a lane. lane 0 = your own, -1 = the one to
    ///  your left, +1 = to your right. Follows the route, so bends are not false alarms.
    /// </summary>
    public static Threat? Oncoming(IReadOnlyList<RoutePoint> route, float front, float mySpeed, int lane,
                                   IEnumerable<Mover> movers)
    {
        Threat? worst = null;
        foreach (var mover in movers)
        {
            Vector2 velocity = Flat(mover.Velocity);
            float speed = velocity.Length();
            if (speed < Moving) continue;

            int nearest = -1;
            float gap = float.MaxValue;
            for (int i = 0; i < route.Count; i++)
            {
                float d = Distance(mover.Position, route[i].Position);
                if (d < gap && MathF.Abs(mover.Position.Y - route[i].Position.Y) < MaxHeight)
                    (nearest, gap) = (i, d);
            }
            if (nearest < 0 || route[nearest].Distance < front) continue;
            // Past the end of what we know about the route, a bend would look like your lane.
            if (nearest == route.Count - 1 || gap > (lane == 0 ? 2.5f : 7.5f)) continue;

            Vector2 direction = DirectionAt(route, nearest);
            if (Vector2.Dot(velocity / speed, direction) > -0.9f) continue; // not coming at you

            float across = Vector2.Dot(Flat(mover.Position - route[nearest].Position), RightOf(direction));
            bool inLane = lane == 0 ? MathF.Abs(across) <= OwnLane
                                    : across * lane > OwnLane && across * lane <= 7f;
            if (!inLane) continue;

            float distance = route[nearest].Distance - front;
            float seconds = distance / (MathF.Max(mySpeed, 0f) + speed);
            if (worst == null || seconds < worst.Value.Seconds)
                worst = new Threat(From.Oncoming, distance, seconds, Id: mover.Id);
        }
        return worst;
    }

    private static bool SharesYourRoad(IReadOnlyList<RoutePoint> route, Vector3 position, Vector2 direction)
    {
        for (int i = 0; i < route.Count; i++)
            if (Distance(position, route[i].Position) < 8f && Vector2.Dot(DirectionAt(route, i), direction) > 0.9f)
                return true;
        return false;
    }

    /// <summary>Whether a light profile from the game files is a traffic light, not a barrier.</summary>
    public static bool IsLightProfile(string profile) =>
        profile.StartsWith("cr_") || profile is "city" or "rnd_bern" or "single_l" or "temporary" or "2ph";

    /// <summary>A roundabout from the points of its circling lanes, in driving order.</summary>
    public static Ring? FindRing(IReadOnlyList<Vector3[]> curves)
    {
        var points = curves.SelectMany(c => c).ToList();
        if (points.Count < 8) return null;

        Vector3 centre = points.Aggregate(Vector3.Zero, (sum, p) => sum + p) / points.Count;
        float radius = points.Average(p => Distance(p, centre));
        if (radius < 6f) return null;

        float turning = 0f;
        foreach (var curve in curves)
            for (int i = 1; i < curve.Length; i++)
            {
                Vector2 a = Flat(curve[i - 1] - centre), b = Flat(curve[i] - centre);
                turning += a.X * b.Y - a.Y * b.X;
            }
        return new Ring(centre, radius, turning >= 0 ? 1 : -1);
    }

    /// <summary>
    ///  Your approach to a roundabout. Null if your route does not enter it. Once the
    ///  front of the truck is on it you have priority over everyone joining.
    /// </summary>
    public static Crossing? Roundabout(IReadOnlyList<RoutePoint> route, Ring ring, float front)
    {
        var inside = route.Where(r => Distance(r.Position, ring.Centre) < ring.Radius + 4f
                                      && MathF.Abs(r.Position.Y - ring.Centre.Y) < 6f).ToList();
        if (inside.Count < 2) return null;

        float entry = inside[0].Distance;
        Vector3 point = inside[0].Position;
        Vector2 heading = DirectionAt(route, route.ToList().IndexOf(inside[0]));
        // Clearly past the entry, so that stopping right at it does not count as being on it.
        Verdict verdict = entry < front - 1.5f ? Verdict.InRoundabout : Verdict.EnterRoundabout;
        return new Crossing(entry, inside[^1].Distance, Turn.Straight, verdict, 0, 0,
                            new Vector3(heading.X, 0, heading.Y), point);
    }

    /// <summary>The soonest vehicle going round the roundabout towards where you join it.</summary>
    public static Threat? Circulating(Ring ring, Vector3 join, IEnumerable<Mover> movers)
    {
        Vector2 target = Flat(join - ring.Centre);
        Threat? soonest = null;
        var coming = new List<(Threat Threat, float Radius)>();
        var queues = new List<(float Arc, float Radius)>();   // standing vehicles on the ring
        foreach (var mover in movers)
        {
            Vector2 offset = Flat(mover.Position - ring.Centre);
            float radius = offset.Length();
            // Only what is on the ring has priority; those still joining do not.
            if (radius < 1f || MathF.Abs(radius - ring.Radius) > 4.5f) continue;
            if (MathF.Abs(mover.Position.Y - ring.Centre.Y) > 6f) continue;

            // How far round it still has to go to reach you.
            float angle = ring.Spin * MathF.Atan2(offset.X * target.Y - offset.Y * target.X,
                                                  Vector2.Dot(offset, target));
            if (angle < 0) angle += MathF.Tau;
            float arc = angle * radius;
            if (MathF.Tau * radius - arc < 8f) arc = 0f; // still beside your entry

            Vector2 velocity = Flat(mover.Velocity);
            float speed = velocity.Length();
            if (speed < Moving)
            {
                queues.Add((arc, radius));
                // Stopped on the roundabout right where you want to join.
                if (arc > 12f || MathF.Abs(radius - ring.Radius) > 4f) continue;
            }
            else
            {
                Vector2 along = ring.Spin * new Vector2(-offset.Y, offset.X) / radius;
                if (Vector2.Dot(velocity / speed, along) < 0.5f) continue; // not going round
            }

            float seconds = arc / MathF.Max(speed, 3f);
            coming.Add((new Threat(From.Left, arc, seconds, speed < Moving, mover.Id), radius));
        }

        foreach (var (threat, radius) in coming)
        {
            // Behind a standing vehicle in the same ring lane it cannot reach you.
            if (queues.Any(q => q.Arc < threat.Distance - 3f && MathF.Abs(q.Radius - radius) < 3f)) continue;
            if (soonest == null || threat.Seconds < soonest.Value.Seconds) soonest = threat;
        }
        return soonest;
    }

    /// <summary>
    ///  Waiting is worth braking for only where the right of way is clear: a give-way
    ///  junction, joining a roundabout, or turning across oncoming traffic.
    /// </summary>
    public static bool ShouldBrake(Crossing crossing, IReadOnlyDictionary<From, Threat> threats,
                                   float mySpeed, float rigLength, float front, float waited = 0f)
    {
        if (crossing.Verdict is Verdict.InRoundabout or Verdict.Lights) return false;
        if (crossing.Verdict is Verdict.Priority or Verdict.Equal)
            threats = threats.Where(t => t.Key == From.Oncoming).ToDictionary(t => t.Key, t => t.Value);
        return MustWait(crossing, threats, mySpeed, rigLength, front, waited);
    }

    /// <summary>
    ///  Should you wait? True if someone you must give way to arrives before your
    ///  whole rig is through.
    /// </summary>
    public static bool MustWait(Crossing crossing, IReadOnlyDictionary<From, Threat> threats,
                                float mySpeed, float rigLength, float front = 0f, float waited = 0f)
    {
        if (crossing.Verdict is Verdict.Lights or Verdict.InRoundabout) return false;
        // Joining a roundabout you only need to get on it; elsewhere your whole rig must get across.
        float clearIn = crossing.Verdict == Verdict.EnterRoundabout
            ? (MathF.Max(crossing.Entry - front, 0f) + rigLength / 2) / MathF.Max(mySpeed, 4f) + 2f
            : (crossing.Exit + rigLength) / MathF.Max(mySpeed, 4f) + 1.5f;

        // Patience: after a few seconds at the line, settle for a shorter gap.
        if (waited > 3f) clearIn = MathF.Max(MathF.Min(clearIn, 3.5f), clearIn - (waited - 3f));

        foreach (var threat in threats.Values)
        {
            // Turning right you neither cross traffic from the right nor oncoming traffic.
            if (crossing.Turn == Turn.Right && threat.From != From.Left) continue;
            // Someone standing still is a chance to go, once you have both had a moment.
            if (threat.Stopped && waited > 2f) continue;

            bool yield = crossing.Verdict switch
            {
                Verdict.GiveWay or Verdict.EnterRoundabout => true,
                Verdict.Equal => threat.From == From.Right
                                 || (threat.From == From.Oncoming && crossing.Turn == Turn.Left),
                // A priority sign does not say who you share it with, so mind oncoming on a left turn.
                _ => threat.From == From.Oncoming && crossing.Turn == Turn.Left
                     && (crossing.Theirs >= crossing.Ours || crossing.Sign == SignKind.Priority),
            };
            if (yield && threat.Seconds < clearIn) return true;
        }
        return false;
    }
}

/// <summary>Works out which way vehicles move from how their positions change.</summary>
public class Tracker
{
    private readonly Dictionary<int, (Vector3 Position, double Time, Vector3 Velocity, Vector3 Raw, float TurnRate)> seen = new();
    private readonly Dictionary<int, double> since = new();

    /// <summary>Watched long enough to say whether it stands: a vehicle just met has no speed yet.</summary>
    public bool Knows(int id, double time) => since.TryGetValue(id, out double at) && time - at > 0.7;

    public Mover Update(int id, Vector3 position, double time)
    {
        if (!seen.TryGetValue(id, out var last) || time - last.Time > 1.0
            || Vector3.Distance(position, last.Position) > 30f)
        {
            seen[id] = (position, time, Vector3.Zero, Vector3.Zero, 0f);
            since[id] = time;
            return new Mover(id, position, Vector3.Zero);
        }

        if (time - last.Time < 0.2) return new Mover(id, position, last.Velocity, last.TurnRate);

        float elapsed = (float)(time - last.Time);
        Vector3 raw = (position - last.Position) / elapsed;
        float rate = 0f;
        if (raw.Length() > 3f && last.Raw.Length() > 3f)
        {
            float swing = MathF.Atan2(last.Raw.X * raw.Z - last.Raw.Z * raw.X, last.Raw.X * raw.X + last.Raw.Z * raw.Z);
            rate = Math.Clamp(float.Lerp(last.TurnRate, swing / elapsed, 0.5f), -0.8f, 0.8f);
        }
        Vector3 velocity = last.Velocity == Vector3.Zero ? raw : Vector3.Lerp(last.Velocity, raw, 0.6f);
        seen[id] = (position, time, velocity, raw, rate);
        return new Mover(id, position, velocity, rate);
    }
}
