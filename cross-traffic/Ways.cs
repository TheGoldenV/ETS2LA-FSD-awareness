using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  Which way traffic may go on a map lane, learnt from the traffic itself. The map gives every lane as a line, and
///  the green line used to run along any of them, either way: on 21 Dec 22:40:52 and 22:41:07 it crossed into the oncoming
///  lane 120 m ahead, and ordinary oncoming cars became "collision ahead". Kinds: 1 the road's right half, 2 its
///  left half, 3 a way through a junction. Says nothing until enough cars agree.
/// </summary>
public sealed class LaneWays
{
    public const int RightHalf = 1, LeftHalf = 2, Junction = 3;
    private const float Enough = 12f, Agree = 0.8f, Keep = 0.99f;
    private readonly float[] with = new float[4], against = new float[4];
    private readonly Queue<(int Id, object Lane)> counted = new();
    private readonly HashSet<(int, object)> seen = new();

    /// <summary>One car on one lane, counted once. <paramref name="along"/>: it goes the way the line's points run.</summary>
    public void Vote(int kind, int car, object lane, bool along)
    {
        if (kind is < 0 or > 3 || !seen.Add((car, lane))) return;     // 0: a one-way road, counted for that lane alone
        counted.Enqueue((car, lane));
        if (counted.Count > 400) seen.Remove(counted.Dequeue());
        var (w, a) = own.GetValueOrDefault(lane);
        if (own.Count > 4000) own.Clear();
        own[lane] = (w + (along ? 1 : 0), a + (along ? 0 : 1));
        with[kind] = with[kind] * Keep + (along ? 1f : 0f);
        against[kind] = against[kind] * Keep + (along ? 0f : 1f);
    }

    public LaneWays() => with[Junction] = Enough;   // a way through a junction is only listed in its own direction

    /// <summary>The lane something drives on: within 0.8 m and lined up with it.</summary>
    public static (Vector3[] Lane, bool Along)? On(IReadOnlyList<Vector3[]> lanes, Vector3 at, Vector3 going)
    {
        var dir = Vector2.Normalize(new Vector2(going.X, going.Z));
        var p = new Vector2(at.X, at.Z);
        (Vector3[], bool)? best = null;
        float nearest = 0.8f;
        foreach (var lane in lanes)
            for (int i = 0; i + 1 < lane.Length; i++)
            {
                if (MathF.Abs(lane[i].X - at.X) > 60f || MathF.Abs(lane[i].Z - at.Z) > 60f || MathF.Abs(lane[i].Y - at.Y) > 3f) continue;
                Vector2 a = new(lane[i].X, lane[i].Z), ab = new Vector2(lane[i + 1].X, lane[i + 1].Z) - a;
                float len = ab.Length();
                if (len < 0.05f) continue;
                float t = Vector2.Dot(p - a, ab) / (len * len), along = Vector2.Dot(ab / len, dir);
                if (t < 0f || t > 1f || MathF.Abs(along) < 0.97f) continue;
                float off = Vector2.Distance(p, a + ab * t);
                if (off < nearest) (best, nearest) = ((lane, along > 0f), off);
            }
        return best;
    }

    /// <summary>
    ///  The middle of the next lane to your right, level with you, if there is one that goes your way. For standing nose
    ///  to nose where the map calls the lane under you yours (21 Dec 22:37: it stood there for 35 s and never tried).
    /// </summary>
    public static Vector3? NextRight(IReadOnlyList<Vector3[]> lanes, Vector3 front, Vector3 forward, Func<Vector3[], int> way)
    {
        Vector2 f = Vector2.Normalize(new Vector2(forward.X, forward.Z)), right = new(-f.Y, f.X), p = new(front.X, front.Z);
        Vector3? best = null;
        float nearest = 6f;
        foreach (var lane in lanes)
            for (int i = 0; i + 1 < lane.Length; i++)
            {
                if (MathF.Abs(lane[i].Y - front.Y) > 3f) continue;
                Vector2 a = new(lane[i].X, lane[i].Z), ab = new Vector2(lane[i + 1].X, lane[i + 1].Z) - a;
                float len = ab.Length();
                if (len < 0.05f) continue;
                float t = Vector2.Dot(p - a, ab) / (len * len), along = Vector2.Dot(ab / len, f);
                if (t < 0f || t > 1f || MathF.Abs(along) < 0.95f || way(lane) is var w && w != 0 && w > 0 != along > 0) continue;
                float across = Vector2.Dot(a + ab * t - p, right);
                if (across < 2.5f || across >= nearest) continue;
                nearest = across;
                best = Vector3.Lerp(lane[i], lane[i + 1], t);
            }
        return best;
    }

    private readonly Dictionary<object, (int With, int Against)> own = new();

    /// <summary>For one lane: what its own traffic showed, if two cars or more agreed; some mod roads are drawn the other way round.</summary>
    /// <param name="map">What the map says (Driven), 0: nothing. It takes four cars to say otherwise: two may be overtaking.</param>
    public int Way(int kind, object lane, int map = 0) =>
        own.TryGetValue(lane, out var seen) && Math.Max(seen.With, seen.Against) >= (map != 0 ? 4 : 2) + 3 * Math.Min(seen.With, seen.Against)
            ? (seen.With > seen.Against ? 1 : -1) : map != 0 ? map : Way(kind);

    /// <summary>
    ///  Which way a road's lanes are driven, from the map alone: +1 the way the points run, -1 the other way. On a two-way road
    ///  the half right of the nodes goes along them, the other against; a one-way road goes as it is listed. 5286 of 5292
    ///  vehicles recorded on 19-22 Dec did. Driving on the left has not been measured: 0.
    /// </summary>
    public static int Driven(bool rightHalf, bool leftHandTraffic) => leftHandTraffic ? 0 : rightHalf ? 1 : -1;

    /// <summary>+1 the way the points run, -1 the other way, 0 not known.</summary>
    public int Way(int kind)
    {
        if (kind is < 1 or > 3) return 0;
        float all = with[kind] + against[kind];
        if (all < Enough) return 0;
        return with[kind] / all >= Agree ? 1 : against[kind] / all >= Agree ? -1 : 0;
    }

    public override string ToString() => string.Join(", ", new[] { "right half", "left half", "junctions" }
        .Select((n, i) => $"{n} {(Way(i + 1) switch { 1 => "with", -1 => "against", _ => "?" })} ({with[i + 1]:F0}:{against[i + 1]:F0})"));
}

/// <summary>
///  Oncoming cars seen passing in the lane right beside you. 21 Dec 22:37:37: Pathfinding took that lane for its own
///  lane 1, moved over at 54 km/h and stood nose to nose for 35 s. Whatever the map says, cars that came at you there a
///  moment ago make it the other direction's lane.
/// </summary>
public sealed class OncomingBeside
{
    private readonly double[] against = { -100, -100 }, with = { -100, -100 };
    private const double Fresh = 15;

    /// <param name="ahead">Metres ahead of the bumper; only level cars count, as bends shift the far ones sideways.</param>
    public void Note(double now, float ahead, float right, float speedAlong)
    {
        if (ahead is < -12f or > 15f || MathF.Abs(right) is < 2.2f or > 6.2f) return;
        int s = right < 0 ? 0 : 1;
        if (speedAlong < -2f) against[s] = now;
        else if (speedAlong > 2f) with[s] = now;
    }

    public bool Is(int side, double now)
    {
        int s = side < 0 ? 0 : 1;
        return now - against[s] < Fresh && against[s] > with[s];
    }
}

/// <summary>How fast the line ahead can be driven, and whether it can be driven at all.</summary>
public static class BendSpeed
{
    /// <summary>m/s now, so that a gentle brake still makes every bend ahead at this sideways force. Large when nothing bends.</summary>
    /// <param name="line">The way ahead from the bumper, in order.</param>
    public static float Limit(IReadOnlyList<Vector2> line, float lateral, float decel = 2f, bool fine = false)
    {
        // Turned over 40 m; fine: over 20, for the sharp corners of a city.
        float step = fine ? 2.5f : 5f;
        var p = Even(line, step);
        float Turn(int i) => i + 10 < p.Count ? Angle(p[i + 2] - p[i], p[i + 10] - p[i + 8]) : 0f;
        float limit = 999f;
        for (int i = 0; i + 10 < p.Count; i++)
        {
            // A sideways jump in the line shows at one end of the window only: a bend shows in the next ones too.
            float a = Turn(i), b = !fine && i + 13 < p.Count ? Turn(i + 3) : a, turned = a * b <= 0f ? 0f : MathF.Min(MathF.Abs(a), MathF.Abs(b));
            if (turned < 0.08f) continue;
            float v = MathF.Sqrt(lateral * 8f * step / turned), at = MathF.Max(i * step - 5f, 0f);
            limit = MathF.Min(limit, MathF.Sqrt(v * v + 2f * decel * at));
        }
        return limit;
    }

    /// <summary>
    ///  Metres to where the line jumps sideways and carries on the same way: a lane change with no room left, or a junction
    ///  that starts in another lane. Null: it does not. No truck can follow that at speed.
    /// </summary>
    public static float? Jump(IReadOnlyList<Vector2> line, float within)
    {
        var p = Even(line, 2f);
        for (int i = 3; i + 6 < p.Count && i * 2f <= within; i++)
        {
            Vector2 before = p[i] - p[i - 3], after = p[i + 6] - p[i + 3], mid = p[i + 3] - p[i];
            if (before.LengthSquared() < 1f || after.LengthSquared() < 1f) continue;
            Vector2 way = Vector2.Normalize(before);
            float aside = MathF.Abs(way.X * mid.Y - way.Y * mid.X);
            if (aside > 2.5f && MathF.Abs(Angle(before, after)) < 0.25f) return i * 2f;
        }
        return null;
    }

    /// <summary>Brake for being this much too fast. This truck answers 0.1 with about 3.5 m/s².</summary>
    public static float Brake(float speed, float limit) =>
        speed > limit + 0.7f ? Math.Clamp(0.04f + (speed - limit) * 0.02f, 0.05f, 0.25f) : 0f;

    private static float Angle(Vector2 a, Vector2 b) => MathF.Atan2(a.X * b.Y - a.Y * b.X, Vector2.Dot(a, b));

    private static List<Vector2> Even(IReadOnlyList<Vector2> line, float step)
    {
        var r = new List<Vector2>();
        if (line.Count == 0) return r;
        r.Add(line[0]);
        float left = step;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector2 a = line[i], d = line[i + 1] - a;
            float len = d.Length(), at = left;
            if (len < 1e-4f) continue;
            for (; at <= len; at += step) r.Add(a + d / len * at);
            left = at - len;
        }
        return r;
    }
}

/// <summary>
///  Going backwards with the assists on and nobody asking for it. 20 Dec 14:33:39: ETS2LA held the brake at a standstill, the
///  gearbox took that for reverse, cruise control then gave full throttle and the truck backed into something at 20 km/h.
///  19 Dec 03:29: it crept back from a barrier too slowly for the speed reading, and stood crosswise for four hours.
///  Brakes, puts drive back in, and holds until ETS2LA pulls forward again.
/// </summary>
public sealed class ReverseGuard
{
    public readonly record struct View(double Now, bool Allowed, bool Busy, int Gear, float Speed, float YourThrottle, float TheirThrottle, Vector2 At, Vector2 Forward);
    /// <summary>Brake is sent as it is, also in reverse. Drive: press the "drive" key once.</summary>
    public readonly record struct Out(float Brake, bool Drive, string? Panel, string? Note);

    private double since = -1, pressed = -100, began, quiet = -100, yours = -100;
    private Vector2 last;
    private float back;
    public bool Active { get; private set; }

    public Out Step(in View v)
    {
        float moved = last == default ? 0f : Vector2.Dot(v.At - last, v.Forward);
        if (MathF.Abs(moved) > 5f) moved = 0f;              // put somewhere else
        last = v.At;
        back = moved > 0f ? MathF.Max(0f, back - moved) : back - moved;

        // Backing up yourself with the assists on (you did on 16 and 19 Dec): not for eight seconds after your last throttle.
        if (v.YourThrottle > 0.3f) yours = v.Now;
        if (!v.Allowed || v.Busy || v.Now - yours < 8)
        {
            Active = false;
            since = -1;
            back = 0f;
            return default;
        }
        if (!Active)
        {
            bool fast = v.Speed < -0.5f, slow = back > 0.6f && v.Speed < 0.3f;
            if (!fast && !slow) { since = -1; return default; }
            if (since < 0) since = v.Now;
            if (v.Now - since < 0.3 || v.Now < quiet) return default;
            Active = true;
            began = v.Now;
            pressed = -100;
            return Hold(v, $"Going backwards ({v.Speed * 3.6f:F0} km/h, gear {v.Gear}) with nobody asking: stopping" + (v.Gear < 0 ? " and selecting drive" : ""));
        }
        bool still = MathF.Abs(v.Speed) < 0.3f;
        if (still && v.Gear >= 0 && (v.TheirThrottle > 0.1f || v.Now - began > 60))
        {
            Active = false;
            since = -1;
            back = 0f;
            return new Out(0f, false, null, "Going backwards: stopped, in drive, handing back");
        }
        if (v.Speed > 0.5f) { Active = false; since = -1; back = 0f; return default; }
        if (v.Gear < 0 && v.Now - began > 8)
        {
            Active = false;
            quiet = v.Now + 20;
            return new Out(0f, false, "STILL IN REVERSE: select drive", "Going backwards: could not get out of reverse, take over");
        }
        return Hold(v, null);
    }

    private Out Hold(in View v, string? note)
    {
        bool drive = v.Gear < 0 && MathF.Abs(v.Speed) < 0.4f && v.Now - pressed >= 1;
        if (drive) pressed = v.Now;
        // Standing in reverse the brake comes off, or the key does nothing.
        float brake = v.Gear < 0 && MathF.Abs(v.Speed) < 0.4f ? 0f : MathF.Abs(v.Speed) < 0.4f ? 0.15f : 0.4f;
        return new Out(brake, drive, "ROLLING BACK: stopping the truck", note);
    }
}

/// <summary>
///  When the green line is the better guide although there is a blue one: the blue line jumps a lane sideways just ahead at
///  speed (a lane change planned with no room left; 21 Dec 22:58:13, 20 Dec 14:26-14:36, seven times), or you
///  have just turned off or pushed over and the blue line still runs where you were.
/// </summary>
public sealed class RouteTrust
{
    private double badAt = -100, jumpAt = -100;
    public string Why { get; private set; } = "";

    /// <param name="jump">Metres to the blue line's sideways jump, if any.</param>
    /// <param name="off">Metres between the truck and the blue line.</param>
    /// <param name="moved">You left the blue line's lane on purpose a moment ago.</param>
    /// <param name="green">There is a green line under the truck to follow instead.</param>
    /// <param name="closed">Metres until the blue line runs onto a closed road.</param>
    public bool Bad(double now, float speed, float? jump, float off, bool moved, bool green, float? closed = null)
    {
        if (!green) { badAt = -100; return false; }
        if (closed is { } c)
        {
            badAt = jumpAt = now;
            Why = $"the blue line goes into a closed road {c:F0} m ahead";
            return true;
        }
        if (speed > 60f / 3.6f && jump is { } j && j < speed * 1.5f)
        {
            badAt = jumpAt = now;
            Why = $"the blue line jumps a lane sideways {j:F0} m ahead";
        }
        else if (off > 2.8f && speed > 2f && (moved || now - jumpAt < 5))
        {
            badAt = now;
            Why = $"the blue line runs {off:F1} m beside you";
        }
        return now - badAt < 0.7;
    }
}

/// <summary>Whether the steering the game reports as yours is.</summary>
public static class YourWheel
{
    /// <summary>
    ///  The game reports full lock from you in bursts, with nobody at the wheel ("it said you are steering when I wasn't").
    ///  A real one moves the wheel away from what the assists send.
    /// </summary>
    public static bool Steers(float user, float game, float sent) =>
        MathF.Abs(user) > 0.15f && (MathF.Abs(user) < 0.95f || (game - sent) * MathF.Sign(user) > 0.06f);
}

/// <summary>
///  Driving against the traffic. 21 Dec 22:41:10 to 22:41:35: Pathfinding had turned onto the wrong half of the road, oncoming
///  cars passed on the right at 50 to 90 km/h, and it ended head-on. Two different cars coming at you on your kerb side
///  within 20 s, and none going your way there, is that. In all recordings it is true twice, both times rightly.
///  Which side that is comes from where oncoming cars usually pass, so it also holds in Britain.
/// </summary>
public sealed class WrongWay
{
    public const float Slow = 30f / 3.6f;
    private const double Window = 20;
    private readonly List<(double T, int Id, int Side)> passes = new();
    private readonly double[] sameWay = { -100, -100 };
    private float left, right;

    public bool Now { get; private set; }

    /// <summary>One vehicle near you, seen from your bumper, right positive.</summary>
    public void Note(double now, int id, float ahead, float across, float along, float sideways)
    {
        if (ahead is < -12f or > 15f || MathF.Abs(across) is < 2.2f or > 8f || MathF.Abs(sideways) > 0.3f * MathF.Abs(along)) return;
        int side = across < 0f ? 0 : 1;
        if (along > 4f) sameWay[side] = now;
        if (along > -4f || passes.Any(p => p.Id == id && p.Side == side)) return;
        passes.Add((now, id, side));
        left = left * 0.98f + (side == 0 ? 1f : 0f);
        right = right * 0.98f + (side == 1 ? 1f : 0f);
    }

    public bool Step(double now)
    {
        passes.RemoveAll(p => now - p.T > Window);
        float all = left + right;
        int kerb = all < 8f ? -1 : left / all > 0.7f ? 1 : right / all > 0.7f ? 0 : -1;
        return Now = kerb >= 0 && now - sameWay[kerb] > Window && passes.Where(p => p.Side == kerb).Select(p => p.Id).Distinct().Count() >= 2;
    }
}

/// <summary>
///  Roads the game has closed: in the map like any other, but not on the game's own map and without traffic. 22 Dec 00:16:31, in
///  a small town: the blue route went straight on into one, up to its red crosses. Not all of them are closed (5 of 2252
///  places driven on were such roads), so one the GPS uses, or that you are on, counts as open. Checked against the map on
///  23 Dec: of six alarms the five false ones were hidden pieces of motorway ("template" road looks) or came at 80 to
///  134 km/h; the real red crosses all stood on small town roads met at under 50.
/// </summary>
public static class ClosedRoads
{
    public static bool Hidden(bool onMap, bool traffic, string look = "") => !onMap && !traffic && !look.StartsWith("template");

    /// <summary>Above this (m/s) the route is not taken for wrong because of one: nobody meets a closed street at 65 km/h.</summary>
    public const float Fastest = 65f / 3.6f;

    /// <summary>Those among the hidden ones that are to be kept off now.</summary>
    public static List<Vector3[]> Closed(IEnumerable<Vector3[]> hidden, Vector3 you, IReadOnlyList<Vector3>? gps) =>
        hidden.Where(l => LanePath.ToLine(l, you) > 2.5f && !(gps is { Count: > 1 } && LanePath.ToLine(gps, l[l.Length / 2]) < 9f)).ToList();

    /// <summary>Ways through a junction that lead nowhere but into a closed road: not to be offered either.</summary>
    public static List<Vector3[]> Into(IReadOnlyList<Vector3[]> all, IReadOnlyList<Vector3[]> closed, Func<Vector3[], bool> junction)
    {
        var into = new List<Vector3[]>();
        if (closed.Count == 0) return into;
        static bool Meet(Vector3 a, Vector3 b) => MathF.Abs(a.Y - b.Y) < 3f && Vector2.DistanceSquared(new(a.X, a.Z), new(b.X, b.Z)) < 2f * 2f;
        var shut = new HashSet<Vector3[]>(closed);
        foreach (var l in all)
        {
            if (!junction(l) || shut.Contains(l)) continue;
            Vector3 end = l[^1];
            if (!closed.Any(c => Meet(c[0], end) || Meet(c[^1], end))) continue;
            if (all.Any(o => o != l && !shut.Contains(o) && (Meet(o[0], end) || (!junction(o) && Meet(o[^1], end))))) continue;     // goes on elsewhere
            into.Add(l);
        }
        return into;
    }

    /// <summary>Metres along the route to the first closed road it runs along, or null.</summary>
    public static float? Ahead(IReadOnlyList<(Vector3 Position, float Distance)> route, IReadOnlyList<Vector3[]> closed, float within)
    {
        if (closed.Count == 0) return null;
        for (int i = 0; i + 1 < route.Count; i++)
        {
            if (route[i].Distance < 0f || route[i].Distance > within) continue;
            foreach (var l in closed)
                // Along it for two points: a route may cross its end inside the junction.
                if (LanePath.ToLine(l, route[i].Position) < 1.2f && LanePath.ToLine(l, route[i + 1].Position) < 1.2f
                    && Vector3.Distance(route[i].Position, route[i + 1].Position) > 0.5f) return route[i].Distance;
        }
        return null;
    }
}
