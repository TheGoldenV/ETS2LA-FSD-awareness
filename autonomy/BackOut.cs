using System.Numerics;
using CrossTraffic;

namespace Autonomy;

/// <summary>The way the rig came, as places it stood at: that much road behind it is known to be free of walls.</summary>
public sealed class BackTrail
{
    public const float Step = 0.25f, Keep = 45f;
    private readonly List<(RigPose[] Rig, float Y)> kept = new();     // newest last

    public void Clear() => kept.Clear();
    public float Length => MathF.Max(0f, (kept.Count - 1) * Step);

    public void Add(RigPose[] rig, float y)
    {
        while (kept.Count > 0)
        {
            var last = kept[^1].Rig;
            Vector2 d = rig[0].Axle - last[0].Axle, f = last[0].Forward;
            float ahead = Vector2.Dot(d, f), side = MathF.Abs(Vector2.Dot(d, new(-f.Y, f.X)));
            // Another trailer, put somewhere else, or it slid there sideways: nobody can roll back that way.
            if (rig.Length != last.Length || d.Length() > 3f || (ahead > Step && side > 0.05f + 0.3f * ahead)) { kept.Clear(); break; }
            if (ahead >= Step) break;
            if (ahead > -Step / 2f) return;
            kept.RemoveAt(kept.Count - 1);          // going back: this bit is ahead again
        }
        kept.Add((rig, y));
        if (kept.Count > Keep / Step + 40) kept.RemoveRange(0, 40);
    }

    /// <summary>From here (first) backwards, a place every 25 cm.</summary>
    public List<(RigPose[] Rig, float Y)> Back(RigPose[] now, float y)
    {
        var way = new List<(RigPose[], float)> { (now, y) };
        float left = Step;
        var (a, ya) = (now, y);
        for (int i = kept.Count - 1; i >= 0; i--)
        {
            var (b, yb) = kept[i];
            if (b.Length != a.Length) break;
            float length = Vector2.Distance(a[0].Axle, b[0].Axle);
            while (length > 0f && left <= length)
            {
                float t = left / length;
                way.Add((a.Select((p, k) => new RigPose(Vector2.Lerp(p.Axle, b[k].Axle, t), Vector2.Normalize(Vector2.Lerp(p.Forward, b[k].Forward, t)))).ToArray(), ya + (yb - ya) * t));
                left += Step;
            }
            left -= length;
            (a, ya) = (b, yb);
        }
        return way;
    }
}

/// <summary>How a rig moves with the wheels turned, forwards and backwards, and how to keep it on a line going backwards.</summary>
public static class BackDrive
{
    public const float Sharpest = 0.15f;        // 1/m, near full lock
    private const float Fold = 0.6f;            // rad between truck and trailer that it steers for at most

    /// <summary>Moves the rig on by some metres (below 0: back) with this curvature at the truck's rear axle, right positive.</summary>
    public static void Move(RigModel rig, RigPose[] at, float metres, float curvature)
    {
        int parts = Math.Max(1, (int)MathF.Ceiling(MathF.Abs(metres) / 0.05f));
        float ds = metres / parts;
        for (int k = 0; k < parts; k++)
        {
            Vector2 was = at[0].At(rig.Units[0].Hitch), f = Turn(at[0].Forward, curvature * ds / 2f);
            at[0] = new RigPose(at[0].Axle + f * ds, Turn(f, curvature * ds / 2f));
            for (int i = 1; i < at.Length; i++)
            {
                var u = rig.Units[i];
                Vector2 to = at[i - 1].At(rig.Units[i - 1].Hitch), g = at[i].Forward, before = at[i].At(u.Hitch);
                g = Turn(g, Vector2.Dot(to - was, new Vector2(-g.Y, g.X)) / u.Pull);
                at[i] = new RigPose(to - g * u.Pull, g);
                was = before;
            }
        }
    }

    /// <summary>
    ///  Curvature to steer with, going backwards along places the rig is to stand at again. A trailer is pushed, so it goes
    ///  where the truck does not point: first the angle that brings the trailer onto its line, then the truck for that angle.
    /// </summary>
    /// <param name="way">Newest first, a step of 25 cm apart.</param>
    /// <param name="near">Where on it the rig was last, updated.</param>
    public static float Steer(RigModel rig, RigPose[] now, IReadOnlyList<RigPose[]> way, ref int near)
    {
        int unit = now.Length > 1 ? 1 : 0;
        for (int i = near; i < Math.Min(way.Count, near + 12); i++)
            if (Vector2.DistanceSquared(way[i][unit].Axle, now[unit].Axle) < Vector2.DistanceSquared(way[near][unit].Axle, now[unit].Axle)) near = i;
        int a = Math.Clamp(near - 2, 0, Math.Max(0, way.Count - 5)), b = Math.Min(way.Count - 1, a + 4);
        float run = MathF.Max((b - a) * BackTrail.Step, 0.01f);
        // Going forwards (from b to a) is what curvature is counted by.
        float truckBend = Angle(way[b][0].Forward, way[a][0].Forward) / run;
        var goal = way[near][unit];
        float off = Vector2.Dot(now[unit].Axle - goal.Axle, new(-goal.Forward.Y, goal.Forward.X)), turned = Angle(goal.Forward, now[unit].Forward);
        if (unit == 0) return Math.Clamp(truckBend - off / 9f + turned * 0.67f, -Sharpest, Sharpest);

        float pull = rig.Units[1].Pull, trailerBend = Angle(way[b][1].Forward, way[a][1].Forward) / run;
        float bend = trailerBend - off / 50f + turned * 0.28f;
        float wish = Math.Clamp(MathF.Asin(Math.Clamp(pull * bend, -0.9f, 0.9f)), -Fold, Fold), angle = Angle(now[1].Forward, now[0].Forward);
        return Math.Clamp(MathF.Sin(angle) / pull + (truckBend - trailerBend) + 0.4f * (angle - wish), -Sharpest, Sharpest);
    }

    /// <summary>Angle from one direction to another, radians, right positive.</summary>
    public static float Angle(Vector2 from, Vector2 to) => MathF.Atan2(from.X * to.Y - from.Y * to.X, Vector2.Dot(from, to));
    private static Vector2 Turn(Vector2 f, float right) { var (s, c) = MathF.SinCos(right); return Vector2.Normalize(new Vector2(f.X * c - f.Y * s, f.X * s + f.Y * c)); }
}

/// <summary>What there is to find a way with.</summary>
/// <param name="Behind">The way it came, from here backwards (BackTrail.Back).</param>
/// <param name="Route">The line it was following, from a little behind the truck on.</param>
/// <param name="Room">Metres free of traffic behind the rig.</param>
/// <param name="Left">How far to the left of the route it may go: less while somebody comes the other way.</param>
public sealed record BackJob(RigModel Rig, List<(RigPose[] Rig, float Y)> Behind, Vector3[] Route, ObstacleField Hard, ObstacleField Rails, IReadOnlyList<RealWay> Ways, Box[] Standing, float Top, float Room, float Left);

/// <param name="Back">Metres to go back first, 0: none.</param>
/// <param name="Way">The places to stand at on the way back, from here on.</param>
/// <param name="Ahead">The line to take from there.</param>
/// <param name="End">Metres along that line after which the route is as good again.</param>
/// <param name="Lane">It is a lane of the game's own traffic.</param>
/// <param name="Air">The least room on the way ahead.</param>
public sealed record BackPlan(float Back, RigPose[][] Way, TightPlan Ahead, float End, bool Lane, float Air);

/// <summary>
///  Finds the shortest way back from which the whole rig gets past what is in the way. Nothing is tried out on the road: every
///  way is driven in thought first, backwards and forwards, with the same steering and the same slow wheels as later in the game.
/// </summary>
public static class BackFinder
{
    private static readonly float[] Distances = { 0f, 3f, 5f, 7f, 9f, 12f, 15f, 18f, 22f, 26f, 30f, 35f, 40f };
    private static readonly float[] Bends = { 0f, -0.05f, 0.05f, -0.1f, 0.1f };
    private static readonly float[] Curves = { 9f, 13f, 18f, 25f, 34f, 45f };
    private const float Least = 0.12f;          // m of air it must have
    private const float Reach = 95f, Farthest = 200f;      // m ahead it looks, and until it must be back on the route

    /// <param name="found">The way it went back for: still good from where it really stands now, it is taken as it is.</param>
    public static BackPlan? Find(BackJob j, BackPlan? found = null)
    {
        if (j.Rig.Count > 2 || j.Behind.Count == 0 || j.Route.Length < 5) return null;
        if (found != null && Drive(j, j.Behind[0].Rig, found.Ahead, found.End) is { } still && still >= Least) return found with { Back = 0f, Way = Array.Empty<RigPose[]>(), Air = still };
        BackPlan? best = null;
        float least = float.MaxValue;
        // The way it came first. Others only when that has nothing: backwards in a bend, to come out at another angle.
        Try(j.Behind.Select(b => b.Rig).ToList(), 0f, true);
        if (best == null)
            foreach (float bend in Bends) Try(Bent(j, bend), 4f, false);
        return best;

        void Try(List<RigPose[]> way, float extra, bool driven)
        {
            float free = Free(j, way, driven), before = -1f;
            foreach (float back in Distances)
            {
                if ((back == 0f && !driven) || back > free || back + extra >= least + 6f) continue;
                // Where it really ends up, going there with its own steering.
                if (Backwards(j, way, back, driven) is not { } start) break;
                if (Forwards(j, start, back, way) is not { } found) { before = -1f; continue; }
                // Rather a little further than needed: from the first place that works, a hand's breadth decides.
                float cost = back + extra + (found.Lane ? 0f : 5f) + (found.Air < 0.3f ? 5f : 0f) + (back > 0f && before < 0f ? 6f : 0f);
                before = back;
                if (cost >= least) continue;
                least = cost;
                best = found with { Back = back, Way = way.Take((int)(back / BackTrail.Step) + 12).ToArray() };
            }
        }
    }

    // Backwards with the wheels held like this. Each place is one the rig can stand at.
    private static List<RigPose[]> Bent(BackJob j, float bend)
    {
        var at = j.Behind[0].Rig.ToArray();
        var way = new List<RigPose[]> { at.ToArray() };
        for (float s = 0f; s < 16f; s += BackTrail.Step)
        {
            // The first metre to turn the wheels.
            BackDrive.Move(j.Rig, at, -BackTrail.Step, bend * MathF.Min(1f, s / 1.5f));
            if (at.Length > 1 && MathF.Abs(BackDrive.Angle(at[1].Forward, at[0].Forward)) > 0.7f) break;
            way.Add(at.ToArray());
        }
        return way;
    }

    // Metres of it that are free. What it touches already does not count until it is clear of that.
    private static float Free(BackJob j, List<RigPose[]> way, bool driven)
    {
        float y = j.Behind[0].Y, room = MathF.Max(0f, j.Room - 3f);
        var clear = new bool[j.Rig.Count];
        for (int i = 0; i < way.Count; i++)
        {
            float back = i * BackTrail.Step;
            if (back > room) return room;
            float h = driven && i < j.Behind.Count ? j.Behind[i].Y : y;
            for (int u = 0; u < j.Rig.Count; u++)
            {
                bool hit = Hit(j, j.Rig.BoxOf(u, way[i][u]), h, driven ? 0f : 0.15f, !driven);
                if (!hit) clear[u] = true;
                else if (clear[u] || back > 4f) return MathF.Max(0f, back - 0.5f);
            }
        }
        return (way.Count - 1) * BackTrail.Step;
    }

    // A wall counts, a railing too, and whoever stands there. The way it came is free of the first two: it was there.
    private static bool Hit(BackJob j, Box box, float y, float margin, bool walls)
    {
        if (walls && (j.Hard.Hits(box, y, margin, j.Top) || j.Rails.Hits(box, y, margin - 0.1f, j.Top))) return true;
        foreach (var b in j.Standing) if (box.Overlaps(b, margin)) return true;
        return false;
    }

    private static RigPose[]? Backwards(BackJob j, List<RigPose[]> way, float back, bool driven)
    {
        var at = way[0].ToArray();
        var touching = at.Select((p, u) => Hit(j, j.Rig.BoxOf(u, p), j.Behind[0].Y, 0f, true)).ToArray();
        int near = 0;
        float bend = 0f;
        for (float s = 0f; s < back; s += 0.1f)
        {
            float wish = BackDrive.Steer(j.Rig, at, way, ref near);
            bend += Math.Clamp(wish - bend, -0.006f, 0.006f);        // the wheels need about two seconds from lock to lock
            BackDrive.Move(j.Rig, at, -0.1f, bend);
            if (at.Length > 1 && MathF.Abs(BackDrive.Angle(at[1].Forward, at[0].Forward)) > 0.9f) return null;
            if (driven || (int)(s * 10f) % 3 != 0) continue;
            for (int u = 0; u < at.Length; u++)
            {
                bool hit = Hit(j, j.Rig.BoxOf(u, at[u]), j.Behind[0].Y, touching[u] ? 0f : 0.1f, true);
                if (!hit) touching[u] = false;
                else if (!touching[u] || s > 2.5f) return null;
            }
        }
        var goal = way[Math.Min(way.Count - 1, (int)(back / BackTrail.Step))];
        for (int u = 0; u < at.Length; u++) if (Vector2.Distance(at[u].Axle, goal[u].Axle) > 0.8f) return null;
        return at;
    }

    private static BackPlan? Forwards(BackJob j, RigPose[] start, float back, List<RigPose[]> way)
    {
        // The route from there on: the way it came, and on along the line from where it stood.
        float pull = j.Rig.Units[0].Pull;
        Vector2 nose = way[0][0].At(pull), forward = way[0][0].Forward;
        var ahead = FitDrive.FromHere(j.Route, nose, forward, 0f).ToList();
        while (ahead.Count > 2 && Vector2.Dot(new Vector2(ahead[0].X, ahead[0].Z) - nose, forward) < 0.5f) ahead.RemoveAt(0);
        if (ahead.Count < 5) return null;
        Vector2 first = new(ahead[0].X, ahead[0].Z), leg = Vector2.Normalize(new Vector2(ahead[1].X, ahead[1].Z) - first);
        Vector2 side = new(-leg.Y, leg.X);
        float off = Vector2.Dot(nose - first, side);
        if (MathF.Abs(off) > 9f) return null;
        var line = new List<Vector3>();
        for (int i = Math.Min(way.Count - 1, (int)((back + 6f) / BackTrail.Step)); i >= 0; i -= 4)
        {
            Vector2 p = way[i][0].At(pull);
            // Beside the route already: from there it goes over to it gently, half before this place and half after.
            p -= side * off * 0.5f * Ease(i * BackTrail.Step / (4f + 3f * MathF.Abs(off)));
            line.Add(new(p.X, i < j.Behind.Count ? j.Behind[i].Y : ahead[0].Y, p.Y));
        }
        float run = 0f, over = 4f + 3f * MathF.Abs(off);
        Vector3 joined = ahead[^1];
        for (int i = 0; i < ahead.Count; i++)
        {
            Vector2 p = new Vector2(ahead[i].X, ahead[i].Z) + side * off * 0.5f * Ease(run / (4f + 3f * MathF.Abs(off)));
            if (line.Count == 0 || Vector2.Distance(new(line[^1].X, line[^1].Z), p) > 0.7f) line.Add(new(p.X, ahead[i].Y, p.Y));
            if (run <= over) joined = ahead[i];
            if (i + 1 < ahead.Count) run += Vector3.Distance(ahead[i], ahead[i + 1]);
            if (run > Farthest + 30f) break;
        }

        bool Solid(Box box, float y) => j.Hard.Hits(box, y, 0f, j.Top);
        bool Taken(Vector3 p) => j.Standing.Any(b => Vector2.DistanceSquared(b.Centre, new(p.X, p.Z)) < 9f);
        Vector2 here = start[0].At(pull);
        int at = 0;
        for (int i = 1; i < line.Count; i++) if (Vector2.DistanceSquared(new(line[i].X, line[i].Z), here) < Vector2.DistanceSquared(new(line[at].X, line[at].Z), here)) at = i;
        BackPlan? made = null;
        // At walking pace a lane can be joined in a few metres.
        if (j.Ways.Count > 0 && WayFinder.Find(line, at, new(here.X, line[at].Y, here.Y), j.Ways, Solid, Taken, 3.2f) is { } swap)
        {
            var other = line.Take(swap.From).Concat(swap.Line).Concat(line.Skip(swap.To + 1)).ToArray();
            made = Fit(other, 1.2f, 1.2f, true, swap.Line[^1]);
        }
        made ??= Fit(line.ToArray(), j.Left, FitJudge.Aside, false, joined);
        if (made != null) return made;

        // Standing at an angle: a curve from where it points to where the route goes, as tight as it has to be.
        Vector2 points = start[0].Forward;
        var on = FitDrive.FromHere(j.Route, here, points, 0f);
        foreach (float reach in Curves)
        {
            float gone = 0f;
            int k = 0;
            while (k + 2 < on.Length && gone < reach) gone += Vector3.Distance(on[k], on[++k]);
            if (gone < reach) break;
            Vector2 to = new(on[k].X, on[k].Z), way2 = Vector2.Normalize(new Vector2(on[k + 1].X, on[k + 1].Z) - to);
            float length = Vector2.Distance(here, to);
            if (length < 4f || Vector2.Dot(points, way2) < 0.2f) continue;
            var curve = new List<Vector3>();
            for (int b = 8; b > 0; b--) curve.Add(new(here.X - points.X * b, on[0].Y, here.Y - points.Y * b));
            int n = Math.Max(6, (int)length);
            for (int i = 0; i <= n; i++)
            {
                float t = i / (float)n, t2 = t * t, t3 = t2 * t;
                Vector2 p = (2 * t3 - 3 * t2 + 1) * here + (t3 - 2 * t2 + t) * length * points + (3 * t2 - 2 * t3) * to + (t3 - t2) * length * way2;
                curve.Add(new(p.X, on[0].Y + (on[k].Y - on[0].Y) * t, p.Y));
            }
            if (Sharp(curve)) continue;
            curve.AddRange(on.Skip(k + 1).TakeWhile(p => Vector3.Distance(p, on[k]) < Reach + 20f));
            if (Fit(curve.ToArray(), MathF.Min(j.Left, 1.5f), 1.5f, false, on[k]) is { } round) return round;
        }
        return null;

        BackPlan? Fit(Vector3[] path, float left, float right, bool lane, Vector3? until)
        {
            // All of the lane, up to where it is back on the route: handed back halfway, ETS2LA would swerve over to its own line.
            float far = Reach;
            if (until is { } goal && lane)
            {
                far = 12f;
                for (int i = at; i + 1 < path.Length && Vector3.Distance(path[i], goal) > 1f; i++) far += Vector3.Distance(path[i], path[i + 1]);
                if (far > Farthest) return null;
            }
            var plan = new TightFit().Plan(new TightInput
            {
                Path = path, Rig = j.Rig, Poses = start, Field = j.Hard, Extra = j.Standing, Speed = 1.5f, MaxLeft = left, MaxRight = right, LookAhead = far, Top = j.Top,
            });
            if (plan.Verdict == TightVerdict.Blocked || plan.Path.Length < 10 || FitJudge.Bad(plan, j.Rails, j.Top)) return null;
            // Until it is back on the route, or at the end of the lane.
            float end = 0f;
            for (int i = 0; i < plan.Along.Length; i++)
                if (MathF.Abs(plan.Offset[i]) > 0.25f && !lane || until is { } u && Vector3.Distance(plan.Path[i], u) < 2.5f) end = plan.Along[i];
            if (end == 0f || end > plan.Along[^1] - 4f) return null;
            end = MathF.Max(end, back) + 3f;
            if (end > plan.Along[^1] - 1f) return null;
            return Drive(j, start, plan, end) is { } air && air >= Least ? new BackPlan(0f, Array.Empty<RigPose[]>(), plan, end, lane, air) : null;
        }
    }

    // Drives it in thought. The least room there was, null: it touched something or lost the line.
    private static float? Drive(BackJob j, RigPose[] start, TightPlan plan, float end)
    {
        var at = start.ToArray();
        float bend = 0f, air = 1f, last = 0f;
        var touching = new bool[at.Length];
        for (int u = 0; u < at.Length; u++) touching[u] = Close(u, 0f);
        const float ds = 0.2f, speed = 1.8f;
        for (float s = 0f; s < end + 40f; s += ds)
        {
            float wish = plan.Steer(j.Rig, at[0], speed);
            bend += Math.Clamp(wish - bend, -0.012f, 0.012f);
            BackDrive.Move(j.Rig, at, ds, bend);
            var (along, off, y) = Place(plan, at[0].At(j.Rig.Units[0].Pull));
            if (off > 0.8f && s > 6f) return null;
            last = y;
            if ((int)(s / ds) % 2 == 0)
                for (int u = 0; u < at.Length; u++)
                {
                    if (touching[u]) { if (!Close(u, 0f)) touching[u] = false; else if (s > 3f) return null; continue; }
                    if (Close(u, 0f)) return null;
                    foreach (float m in new[] { Least, 0.3f }) if (air > m && Close(u, m)) { air = m - 0.01f; break; }
                }
            if (along >= end) return off < 0.5f ? air : null;
        }
        return null;

        bool Close(int u, float margin)
        {
            var box = j.Rig.BoxOf(u, at[u]);
            float y = last != 0f ? last : j.Behind[0].Y;
            return Hit(j, box, y, margin, true);
        }
    }

    /// <summary>Metres along the line, metres beside it, and how high it is there.</summary>
    public static (float Along, float Off, float Y) Place(TightPlan plan, Vector2 at)
    {
        int best = 0;
        float least = float.MaxValue;
        for (int i = 0; i < plan.Path.Length; i++)
        {
            float d = Vector2.DistanceSquared(new(plan.Path[i].X, plan.Path[i].Z), at);
            if (d < least) (least, best) = (d, i);
        }
        return (plan.Along[Math.Min(best, plan.Along.Length - 1)], MathF.Sqrt(least), plan.Path[best].Y);
    }

    private static bool Sharp(List<Vector3> line)
    {
        for (int i = 2; i + 2 < line.Count; i++)
        {
            Vector2 a = new(line[i].X - line[i - 2].X, line[i].Z - line[i - 2].Z), b = new(line[i + 2].X - line[i].X, line[i + 2].Z - line[i].Z);
            if (MathF.Abs(BackDrive.Angle(a, b)) > 0.14f * (a.Length() + b.Length()) / 2f) return true;
        }
        return false;
    }

    private static float Ease(float t) { t = Math.Clamp(t, 0f, 1f); return 1f - t * t * (3f - 2f * t); }
}

/// <param name="Allowed">Assists on, switch on, the scan can be believed, nobody stronger at the wheel, not in the yard.</param>
/// <param name="YouAct">Your foot or your hands.</param>
/// <param name="Waits">What it is standing for that will pass by itself.</param>
/// <param name="Stood">Seconds it has been standing before something solid in the way (FitDrive.Stood).</param>
/// <param name="Hit">Seconds since the last damage.</param>
/// <param name="Touches">Something solid is right at the front bumper.</param>
/// <param name="Job">What there is to find a way with, null: the scan does not cover this place.</param>
public readonly record struct BackView(double Now, bool Allowed, bool YouAct, string Waits, float Speed, int Gear, RigModel Rig, RigPose[] At, float Y,
    double Stood, double Hit, bool Touches, float Behind, bool Approaching, float Gain, float Wheel, Func<BackJob?> Job);

/// <param name="Steer">What to send, null: nothing.</param>
/// <param name="Order">Pedals and gears for going back.</param>
/// <param name="Hold">Going round it: drive this fast, with all the usual brakes. 0: stand.</param>
public readonly record struct BackOutcome(float? Steer, BackOrder? Order, float? Hold, string Panel, string? Note, bool Alarm = false);

/// <summary>
///  Gets the truck out of a place where the way on is closed by something solid. It only starts when it understands why it is
///  standing: the scan shows what is in the way, and there is no light, barrier or vehicle to wait for. Then it looks for a way,
///  goes back no further than that takes, looks again from where it stands, and goes round. Nothing found: it says so and stays.
/// </summary>
public sealed class BackOut
{
    public enum Phase { Idle, Looking, Shifting, Backing, ToDrive, LookingAgain, Round }
    public Phase Now { get; private set; }
    public bool Busy => Now != Phase.Idle;
    public BackPlan? Plan { get; private set; }

    private static readonly BackOutcome Nothing = new(null, null, null, "", null);
    private const float Patience = 3.5f;        // s standing before it does anything
    private const float Slowest = 0.55f, Back = 1.1f;      // m/s
    public const float Forward = 2.2f;          // m/s, round it
    private const float SamePlace = 30f;

    private readonly BackTrail trail = new();
    private readonly Func<BackJob, BackPlan?, Task<BackPlan?>> find;
    private Task<BackPlan?>? search;
    private double since, pressed = -100, stoodSince = -1, quietUntil = -100, slowSince = -1;
    private Vector2 lastPlace = new(float.NaN), quietPlace = new(float.NaN);
    private int tries, near;
    private Vector2 from;
    private float steer, moved;
    private RigPose[][] way = Array.Empty<RigPose[]>();

    /// <param name="find">How to look for a way, left out: on a thread of its own.</param>
    public BackOut(Func<BackJob, BackPlan?, Task<BackPlan?>>? find = null) =>
        this.find = find ?? ((job, found) => Task.Factory.StartNew(() =>
        {
            Thread.CurrentThread.Priority = ThreadPriority.BelowNormal;
            return BackFinder.Find(job, found);
        }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default));

    public List<(RigPose[] Rig, float Y)> Came(RigPose[] now, float y) => trail.Back(now, y);

    private void Go(Phase phase, double now) { Now = phase; since = now; pressed = -100; }

    private BackOutcome Over(in BackView v, string? note, bool alarm = false, double quiet = 20)
    {
        // Left in reverse it puts drive back in first.
        bool reverse = v.Gear < 0 && Now is Phase.Backing or Phase.Shifting or Phase.ToDrive;
        (Now, search, Plan) = (Phase.Idle, null, null);
        (stoodSince, quietUntil, quietPlace) = (-1, v.Now + quiet, v.At[0].Axle);
        return new(null, reverse ? new BackOrder(v.Now, 0f, 0f, false, true, "back to drive") : null, null, "", note, alarm);
    }

    public BackOutcome Step(in BackView v)
    {
        double now = v.Now;
        if (v.At.Length == 0) return Nothing;
        trail.Add(v.At, v.Y);
        if (v.YouAct || !v.Allowed)
        {
            stoodSince = -1;
            return Busy ? Over(v, v.YouAct ? "Back up: over to you" : "Back up: ended, the assists are off or somebody else steers") : Nothing;
        }

        switch (Now)
        {
            case Phase.Idle:
            {
                // Standing for no other reason than what the scan shows, or against something after a hit.
                bool stuck = MathF.Abs(v.Speed) < 0.15f && v.Waits == "" && (v.Stood > 0 || (v.Touches && v.Hit < 60));
                if (!stuck) { stoodSince = -1; return Nothing; }
                if (stoodSince < 0) stoodSince = now;
                if (now - stoodSince < Patience) return Nothing;
                if (now < quietUntil && Vector2.Distance(quietPlace, v.At[0].Axle) < 5f) return Nothing;
                if (Vector2.Distance(lastPlace, v.At[0].Axle) is var far && !(far < SamePlace)) (tries, lastPlace) = (0, v.At[0].Axle);
                if (tries >= 3) return Over(v, "Back up: tried three times here: over to you", true, 120);
                if (v.Rig.Count > 2) return Over(v, "Back up: not with two trailers: over to you", true, 120);
                if (v.Job() is not { } job) return Nothing;
                search = find(job, null);
                Go(Phase.Looking, now);
                return Stand(v, "STUCK: looking for a way round", $"Back up: standing before something solid for {now - stoodSince:F0} s and nothing to wait for: looking for a way round");
            }

            case Phase.Looking:
            case Phase.LookingAgain:
            {
                if (search is not { IsCompleted: true } done) return now - since > 25 ? Over(v, "Back up: the search took too long", true) : Stand(v, "STUCK: looking for a way round", null);
                search = null;
                if (done.IsFaulted || done.Result is not { } plan)
                    return Over(v, done.IsFaulted ? $"Back up: {done.Exception?.InnerException?.Message}" : "Back up: found no way round it that the whole rig fits through: over to you", true, 60);
                Plan = plan;
                string what = plan.Lane ? "the lane that traffic takes" : "a way round";
                if (plan.Back <= 0f)
                {
                    Go(Phase.Round, now);
                    steer = v.Wheel;
                    slowSince = -1;
                    return Stand(v, "GOING ROUND IT", $"Back up: {what} is open from here, {plan.Air:F1} m of air at least: going");
                }
                if (Now == Phase.LookingAgain && tries >= 3) return Over(v, "Back up: still no way from here: over to you", true, 60);
                if (v.Approaching || v.Behind < plan.Back + 3f) return Over(v, $"Back up: would have to go back {plan.Back:F0} m, but there is somebody behind: waiting", false, 5);
                tries++;
                way = plan.Way;
                (near, moved, from, steer) = (0, 0f, v.At[0].Axle, v.Wheel);
                Go(Phase.Shifting, now);
                return Gear(v, true, $"Back up: {what} is open from {plan.Back:F0} m further back, {plan.Air:F1} m of air at least: going back");
            }

            case Phase.Shifting:
                if (v.Gear < 0 && MathF.Abs(v.Speed) < 0.4f) { Go(Phase.Backing, now); goto case Phase.Backing; }
                if (now - since > 4) return Over(v, "Back up: reverse did not go in: over to you", true, 120);
                return Gear(v, true, null);

            case Phase.Backing:
            {
                float want = Plan!.Back;
                moved = Vector2.Dot(from - v.At[0].Axle, way[0][0].Forward) is var straight && straight > 0f ? MathF.Max(straight, near * BackTrail.Step) : 0f;
                bool folds = v.At.Length > 1 && MathF.Abs(BackDrive.Angle(v.At[1].Forward, v.At[0].Forward)) > 0.95f;
                string? stop = moved >= want ? $"went back {moved:F0} m"
                    : v.Gear >= 0 ? "reverse fell out"
                    : v.Hit < now - since ? "touched something going back"
                    : folds ? "the trailer folds"
                    : v.Approaching || v.Behind < 2.5f ? "somebody behind"
                    : now - since > 6 + 3 * want ? "it took too long"
                    : now - since > 4 && moved < 0.3f ? "it does not move back"
                    : Beside(v) > 1.2f ? "off the line"
                    : null;
                if (stop != null)
                {
                    Go(Phase.ToDrive, now);
                    return Gear(v, false, $"Back up: {stop}, back to drive");
                }
                float wish = BackDrive.Steer(v.Rig, v.At, way, ref near), left = want - moved, pace = MathF.Min(Back, 0.5f + left * 0.3f);
                float throttle = v.Speed > -Slowest ? 0.3f : v.Speed > -pace ? 0.15f : 0f, brake = v.Speed < -pace - 0.4f ? 0.25f : 0f;
                return new(Turn(v, wish, 1f), new BackOrder(now, brake, throttle, false, false, $"BACKING UP: {MathF.Max(left, 0f):F0} m to go"), null, $"BACKING UP: {MathF.Max(left, 0f):F0} m to go, then round it", null);
            }

            case Phase.ToDrive:
                if (v.Gear >= 0 && MathF.Abs(v.Speed) < 0.3f && now - since > 0.5)
                {
                    if (v.Job() is not { } job) return Over(v, "Back up: the scan is gone: over to you", true);
                    search = find(job, moved >= Plan!.Back - 1.5f ? Plan : null);
                    Go(Phase.LookingAgain, now);
                    return Stand(v, "STUCK: looking for a way round", null);
                }
                if (now - since > 6) return Over(v, "Back up: still in reverse: over to you", true);
                return Gear(v, false, null);

            case Phase.Round:
            {
                var plan = Plan!;
                var (along, off, _) = BackFinder.Place(plan.Ahead, v.At[0].At(v.Rig.Units[0].Pull));
                // Not before it points the way the line goes.
                int next = Math.Min(Array.FindIndex(plan.Ahead.Along, a => a >= along) + 2, plan.Ahead.Path.Length - 1), prior = Math.Max(0, next - 4);
                bool turned = next > prior && MathF.Abs(BackDrive.Angle(new(plan.Ahead.Path[next].X - plan.Ahead.Path[prior].X, plan.Ahead.Path[next].Z - plan.Ahead.Path[prior].Z), v.At[0].Forward)) > 0.09f;
                if (along >= plan.End && (!turned && off < 0.5f || along >= plan.End + 15f || along >= plan.Ahead.Along[^1] - 3f)) return Over(v, "Back up: past it, the route goes on", false, 3);
                if (off > 1.3f) return Over(v, $"Back up: {off:F1} m off the line: over to you", true);
                if (v.Hit < now - since) return Over(v, "Back up: touched something: over to you", true, 120);
                // Stood still on the way for a reason of its own: a barrier, somebody ahead. Without one it has not worked.
                if (v.Speed > 0.2f || v.Waits != "") slowSince = -1; else if (slowSince < 0) slowSince = now;
                if (slowSince >= 0 && now - slowSince > 8) return Over(v, "Back up: it does not get on: over to you", true);
                if (now - since > 180) return Over(v, "Back up: took too long: over to you", true);
                float pace = Forward;
                for (int i = 0; i < plan.Ahead.Along.Length && i < plan.Ahead.Speeds.Length; i++)
                    if (plan.Ahead.Along[i] >= along - 1f && plan.Ahead.Along[i] < along + 6f) pace = MathF.Min(pace, MathF.Max(plan.Ahead.Speeds[i], 1.2f));
                return new(Turn(v, plan.Ahead.Steer(v.Rig, v.At[0], v.Speed), 1f), null, pace, $"GOING ROUND IT: {plan.End - along:F0} m to go", null);
            }
        }
        return Nothing;
    }

    // Metres beside the line, going back.
    private float Beside(in BackView v)
    {
        int u = v.At.Length > 1 ? 1 : 0;
        float least = float.MaxValue;
        for (int i = Math.Max(0, near - 4); i < Math.Min(way.Length, near + 13); i++) least = MathF.Min(least, Vector2.Distance(way[i][u].Axle, v.At[u].Axle));
        return least;
    }

    private double turnedAt = -100;
    private float Turn(in BackView v, float curvature, float limit)
    {
        float dt = (float)Math.Clamp(v.Now - turnedAt, 0.01, 0.1), want = Math.Clamp(curvature / (MathF.Abs(v.Gain) > 0.02f ? v.Gain : -0.155f), -limit, limit);
        turnedAt = v.Now;
        return steer = Math.Clamp(want, steer - 0.9f * dt, steer + 0.9f * dt);
    }

    private BackOutcome Stand(in BackView v, string panel, string? note) => new(null, null, 0f, panel, note);

    // A press a second: the game takes it as a key.
    private BackOutcome Gear(in BackView v, bool reverse, string? note)
    {
        bool press = v.Now - pressed >= 1 && MathF.Abs(v.Speed) < 0.5f;
        if (press) pressed = v.Now;
        bool rolls = v.Speed < -0.2f;
        return new(null, new BackOrder(v.Now, rolls ? 0.35f : 0.12f, 0f, press && reverse, press && !reverse, reverse ? "BACKING UP: selecting reverse" : "BACKING UP: back to drive"), null, reverse ? "BACKING UP: selecting reverse" : "BACKING UP: back to drive", note);
    }
}
