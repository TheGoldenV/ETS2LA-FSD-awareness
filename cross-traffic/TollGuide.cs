using System.Numerics;

namespace CrossTraffic;

/// <summary>A barrier post as the game reports it: where it really stands, whatever the map says.</summary>
public readonly record struct Post(int Id, Vector2 At, int State);

/// <summary>What the toll guide sees this tick. Positions are flat (x, z).</summary>
public readonly record struct GuideView(
    double Now, bool Allowed, bool On, float Speed, float? Gain, bool YouSteer,
    Vector2 Front, Vector2 Forward, float RigLength, float Curvature,
    IReadOnlyList<Post> Posts, IReadOnlyList<Vector2>? Route);

/// <summary>Steering (null: leave it to lane assist), panel and diary lines, and the line to draw.</summary>
public readonly record struct GuideOut(float? Steer, string? Panel, string? Note, Vector2[]? Line, bool Steering);

/// <summary>
///  Through the middle of a toll booth. Map mods often place the route off the real booths, so
///  lane assist steers into the island. The barrier posts come from the game itself, so the
///  booth opening is taken from them: the lane's middle is about 3 m right of its post (measured
///  on clean passes in your recordings). Steers there from up to 100 m out, holds until the last
///  trailer is past, then hands back to lane assist.
/// </summary>
public class TollGuide
{
    public const float PostToMiddle = 3.0f;   // m right of the post, measured
    public const float Ahead = 100f;          // starts this far before the barrier row
    public const float LockAt = 60f;          // keeps to the booth chosen by now
    public const float Clear = 8f;            // m the last trailer goes past before letting go
    public const float Fastest = 50f / 3.6f;
    public const float MaxSteer = 0.25f, Rate = 0.5f;

    public enum State { Off, On, Easing }
    public State Now { get; private set; }

    private sealed record Plan(Vector2 Centre, Vector2 Road, Vector2 Across, float RowAlong, float Pitch, float RouteOff);

    private Plan? locked;
    private double last;
    private float steer, help, closest;
    private double since;                    // when it took over
    /// <summary>Last metres right of the booth line, and heading (radians): for the diary.</summary>
    public float Side { get; private set; }
    public float Heading { get; private set; }
    public float Steer => steer;
    private string why = "";
    private bool spent;     // stopped short of this booth: not again until past it

    public GuideOut Step(in GuideView v)
    {
        double dt = last > 0 ? Math.Clamp(v.Now - last, 0, 0.2) : 0.1;
        last = v.Now;

        Plan? plan = locked ?? Find(v);
        if (locked != null) plan = locked with { RowAlong = Vector2.Dot(locked.Centre - v.Front, v.Forward) };
        Vector2[]? line = plan == null ? null : new[] { plan.Centre - plan.Road * 60f, plan.Centre + plan.Road * 20f };

        switch (Now)
        {
            case State.Off:
            {
                if (plan == null) spent = false;
                if (spent || plan == null || !v.On || !v.Allowed || v.Gain == null || v.YouSteer || v.Speed > Fastest || v.Speed < 0.5f
                    || plan.RowAlong > Ahead || plan.RowAlong < 5f)
                    return new GuideOut(null, null, null, line, false);
                var (side, heading) = Where(v, plan);
                if (MathF.Abs(side) > MathF.Min(plan.Pitch / 2f, 3.6f) || MathF.Abs(heading) > 20f * MathF.PI / 180f)
                    return new GuideOut(null, null, null, line, false);
                Now = State.On;
                steer = help = 0f;
                closest = MathF.Abs(side);
                since = v.Now;
                string route = MathF.Abs(plan.RouteOff) < 0.3f ? "on the route"
                    : $"{MathF.Abs(plan.RouteOff):F1} m {(plan.RouteOff > 0 ? "left" : "right")} of the route";
                return Drive(v, plan, dt, line, $"Toll guide: steering to the booth opening {plan.RowAlong:F0} m ahead, {route}");
            }
            case State.On:
            {
                if (!v.Allowed || !v.On || v.YouSteer)
                {
                    // You took over or switched off: let go of the wheel at once.
                    Now = State.Off;
                    locked = null;
                    spent = true;
                    return new GuideOut(0f, null, v.YouSteer ? "Toll guide: you steered, let go" : "Toll guide: off, let go", line, false);
                }
                if (plan == null) return Ease(v, "barrier lost", "Toll guide: barrier lost, lane assist steers");
                if (plan.RowAlong < LockAt) locked = plan;
                var (side, heading) = Where(v, plan);
                // 19 Dec 03:28: the truck stood in the booth, crept back, and the guide held the wheel hard over for four
                // hours while the truck came round to 81 degrees.
                if (v.Speed < -0.3f) return Ease(v, "rolling backwards", "Toll guide: rolling backwards, let go");
                if (MathF.Abs(heading) > 35f * MathF.PI / 180f) return Ease(v, "crooked in the booth", "Toll guide: crooked in the booth, let go. Steer yourself");
                closest = MathF.Min(closest, MathF.Abs(side));
                if (plan.RowAlong < -(v.RigLength + Clear)) return Ease(v, "", "Toll guide: through, lane assist steers");
                // Not in the first 1.5 s: the truck may still be swinging from before (18:34:59 on 11 Dec).
                if (v.Now - since > 1.5 && (MathF.Abs(side) > closest + 1f || MathF.Abs(side) > 4f))
                    return Ease(v, "drifting from the booth", "Toll guide: drifting from the booth, stopped. Steer yourself");
                if (v.Speed > Fastest + 10f / 3.6f) return Ease(v, "too fast", "Toll guide: too fast for the booth, stopped");
                return Drive(v, plan, dt, line, null);
            }
            case State.Easing:
            {
                if (!v.Allowed || v.YouSteer) { Now = State.Off; return new GuideOut(0f, null, null, line, false); }
                steer += Math.Clamp(-steer, -2f * (float)dt, 2f * (float)dt); // about 0.5 s
                if (MathF.Abs(steer) < 0.005f)
                {
                    Now = State.Off;
                    locked = null;
                    return new GuideOut(0f, null, null, line, false); // one last 0: the game keeps the last value
                }
                return new GuideOut(steer, why.Length > 0 ? $"STEER YOURSELF: {why}" : null, null, line, true);
            }
        }
        return default;
    }

    private GuideOut Ease(in GuideView v, string reason, string note)
    {
        Now = State.Easing;
        spent = reason.Length > 0;
        locked = null;
        why = reason;
        return new GuideOut(steer, reason.Length > 0 ? $"STEER YOURSELF: {reason}" : null, note, null, true);
    }

    private GuideOut Drive(in GuideView v, Plan plan, double dt, Vector2[]? line, string? note)
    {
        var (side, heading) = Where(v, plan);
        (Side, Heading) = (side, heading);
        float want = LaneKeep.Law(v.Speed, side, heading, 0f, ref help, dt);
        float target = MathF.Abs(v.Speed) < 0.3f ? steer : Math.Clamp(want / v.Gain!.Value, -MaxSteer, MaxSteer); // standing: leave the wheel
        steer += Math.Clamp(target - steer, -Rate * (float)dt, Rate * (float)dt);
        string panel = plan.RowAlong > 0 ? $"TOLL GUIDE: to the booth opening, {plan.RowAlong:F0} m" : "TOLL GUIDE: through the booth";
        return new GuideOut(steer, panel, note, line, true);
    }

    /// <summary>Metres right of the guide line, and radians it points right of the truck.</summary>
    private static (float Side, float Heading) Where(in GuideView v, Plan plan) =>
        (Vector2.Dot(v.Front - plan.Centre, plan.Across),
         MathF.Atan2(v.Forward.X * plan.Road.Y - v.Forward.Y * plan.Road.X, Vector2.Dot(v.Forward, plan.Road)));

    private static Vector2 Right(Vector2 f) => new(-f.Y, f.X);

    /// <summary>The nearest row of barriers ahead, and in it the booth the route leads to.</summary>
    private static Plan? Find(in GuideView v)
    {
        Vector2 front = v.Front, forward = v.Forward;
        var ahead = v.Posts.Select(p => (Post: p, Along: Vector2.Dot(p.At - front, forward)))
                           .Where(p => p.Along is > -5f and <= Ahead + 20f).OrderBy(p => p.Along).ToList();
        if (ahead.Count == 0) return null;
        float rowAt = ahead[0].Along;
        var row = ahead.Where(p => p.Along < rowAt + 4f).Select(p => p.Post.At).ToList();

        // The road runs square to the row of posts; with one post, along the route (or the truck).
        Vector2 road = forward;
        if (row.Count >= 2)
        {
            var sorted = row.OrderBy(p => Vector2.Dot(p - front, Right(forward))).ToList();
            Vector2 across0 = Vector2.Normalize(sorted[^1] - sorted[0]);
            Vector2 r = new(across0.Y, -across0.X); // square to the row
            if (Vector2.Dot(r, forward) < 0) r = -r;
            if (Vector2.Dot(r, forward) > MathF.Cos(35f * MathF.PI / 180f)) road = r;
        }
        else if (v.Route is { Count: > 1 } route)
        {
            int i = Enumerable.Range(0, route.Count).MinBy(n => Vector2.DistanceSquared(route[n], row[0]));
            Vector2 d = route[Math.Min(i + 1, route.Count - 1)] - route[Math.Max(i - 1, 0)];
            if (d.LengthSquared() > 0.01f && Vector2.Dot(Vector2.Normalize(d), forward) > 0.8f) road = Vector2.Normalize(d);
        }
        Vector2 across = Right(road);

        // Each booth's middle, from its post: about 3 m right, or half way to a close neighbour.
        var posts = row.OrderBy(p => Vector2.Dot(p, across)).ToList();
        var gaps = posts.Zip(posts.Skip(1), (a, b) => Vector2.Dot(b - a, across)).Where(g => g > 1f).ToList();
        float pitch = gaps.Count > 0 ? gaps.OrderBy(g => g).ElementAt(gaps.Count / 2) : 7.2f;
        var centres = new List<Vector2>();
        for (int i = 0; i < posts.Count; i++)
        {
            float gap = i + 1 < posts.Count ? Vector2.Dot(posts[i + 1] - posts[i], across) : float.MaxValue;
            centres.Add(posts[i] + across * (gap < PostToMiddle + 1.2f ? gap / 2f : PostToMiddle));
        }

        // The booth the route leads to; with no route, the one you are heading for.
        Vector2 aim = front + forward * rowAt;
        if (v.Route is { Count: > 1 } path)
            aim = path.MinBy(p => MathF.Abs(Vector2.Dot(p - posts[0], road)));
        Vector2 centre = centres.MinBy(c => MathF.Abs(Vector2.Dot(c - aim, across)));
        float rowAlong = Vector2.Dot(centre - front, forward);
        return new Plan(centre, road, across, rowAlong, pitch, Vector2.Dot(aim - centre, across));
    }
}
