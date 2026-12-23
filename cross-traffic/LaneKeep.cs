using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  Learns, from what ETS2LA's lane assist sends and how the truck then turns, how much the
///  truck curves per unit of steering sent. Sign included: nothing is assumed, so until it has
///  watched lane assist steer through a few bends it knows nothing and the fallback stays off.
/// </summary>
public class SteerLearner
{
    public const double Lag = 0.6;          // seconds from sending to the truck turning
    private const double Keep = 0.998;      // per sample: about the last 1000 samples count
    private const float Enough = 0.02f;     // sum of squared steering before it trusts itself

    // Lane assist sends on its own thread.
    private readonly object gate = new();
    private readonly Queue<(double T, float S)> sent = new();
    private double sxy, sxx;
    private float? trusted;                 // last good answer, kept through long straights

    public void Sent(double now, float steer)
    {
        lock (gate)
        {
            sent.Enqueue((now, steer));
            while (sent.Count > 0 && now - sent.Peek().T > 3) sent.Dequeue();
        }
    }

    /// <param name="curvature">1/m, right positive: turn rate over speed.</param>
    public void Seen(double now, float curvature, float speed)
    {
        if (speed < 8f) return;
        // What was sent a lag ago.
        (double T, float S)? then = null;
        lock (gate)
            foreach (var x in sent)
                if (MathF.Abs((float)(now - Lag - x.T)) < 0.15f) then = x;
        if (then is not { } s || MathF.Abs(s.S) is < 0.01f or > 0.6f) return;
        // Learn the answer at walking pace: the truck steers softer the faster it goes.
        float u = s.S * Soft(speed);
        sxy = sxy * Keep + u * curvature;
        sxx = sxx * Keep + u * u;
        if (sxx >= Enough && (float)(sxy / sxx) is var g && MathF.Abs(g) is > 0.06f and < 0.4f) trusted = g;
    }

    /// <summary>Curvature per unit of steering sent, or null until it is sure.</summary>
    /// <summary>How much softer the truck steers at speed: half as much at 150 km/h.</summary>
    public static float Soft(float speed) => 1f / (1f + (speed / 41.7f) * (speed / 41.7f));

    /// <summary>Curvature per unit of steering sent at this speed, or null until it is sure.</summary>
    public float? GainAt(float speed) => trusted * Soft(speed);
}

/// <summary>What the fallback sees this tick.</summary>
public readonly record struct KeepView(
    double Now, bool Allowed, bool LaneMode, bool Route, double SinceRoute, float Speed,
    float Offset,          // metres your front is right of the lane's middle
    float Heading,         // radians the lane turns right of where you point
    float RoadCurve,       // 1/m the lane bends just ahead, right positive
    float LaneLeft,        // metres of lane known ahead
    float Curvature,       // 1/m the truck is turning now, right positive
    float? Gain,
    float GameSteer = 0f,  // where the wheel is now, so taking over does not jerk it
    float? Planned = null, // curvature the trailer plan wants (Swing); without one, the line's own bend and distance decide
    bool Resume = false,   // the GPS still leads on and you are not at the wheel or at your destination: keep at it until the blue line is back
    bool Alone = false,    // nobody else steers at road speed: giving up is no choice, from further off as well
    bool Asked = false);   // you asked for this line (turn desire): from standstill too, and however long it takes

/// <summary>What to send: a steering value, or null to send nothing.</summary>
/// <summary>Weight: against lane assist's 1.</summary>
public readonly record struct KeepOut(float? Steer, string? Panel, string? Note, float Weight = 100f);

/// <summary>
///  While Pathfinding has dropped the route, keeps the truck in the lane it is in by steering
///  along the map's lane line. Only on the way the truck was going, only for a few seconds of
///  missing route, and never through a junction it has no lines for. Ends by easing the wheel
///  back to straight and calling you.
/// </summary>
public class LaneKeep
{
    public const float MinSteer = 0.03f, Rate = 0.5f;   // per second; the floor, see SteerLimit
    public const double Longest = 30, LongestOnLine = 120, Steady = 0.4;   // well on the line it may go on for the 2 minutes it may start in

    /// <summary>
    ///  Steering it may use. 15 Dec 20:24: route lost at 17 km/h in a small street, it steered 0.25 for a second (its whole
    ///  limit), could not make the bend, and gave up. About 5 m/s² sideways is allowed at any speed.
    ///  (21 Dec: it was never under 0.25, which at 168 km/h is 40 m/s²; now 0.2 at 50 km/h, 0.05 at 100.)
    /// </summary>
    public static float SteerLimit(float speed, float gain) =>
        Math.Clamp(5f / (MathF.Max(speed, 3f) * MathF.Max(speed, 3f) * MathF.Max(MathF.Abs(gain), 0.05f)), MinSteer, 0.7f);

    /// <summary>How fast the wheel may move: twice as fast under 30 km/h, where bends come within metres.</summary>
    public static float RateAt(float speed) => speed < 30f / 3.6f ? 2f * Rate : Rate;
    public const float FarAlone = 7.5f;                       // m off the lane from which it still brings the truck back when nobody else steers
    private const float Settle = 0.7f, Damp = 3f;              // rad/s; 2 = critically damped
    public enum State { Off, On, Easing }
    public State Now { get; private set; }

    private double since, last, backAt = -1;
    private const double Handing = 0.8;    // s
    private double handedAt = -100;
    private float aim, steer, wrongFor, help, smooth, closest, was, leaving;   // leaving: m/s away from the line, smoothed
    private string why = "";
    private bool spent;                  // stopped once: not again until the route is back
    private double spentAt;
    private int retries;                 // times it tried again after giving up, for this route loss

    /// <summary>Back to off, as at the start.</summary>
    public void Reset()
    {
        Now = State.Off;
        steer = wrongFor = help = 0f;
        spent = false;
        retries = 0;
        last = 0;
    }

    /// <summary>
    ///  Curvature wanted (1/m, right positive) to follow a line: its bend, back towards its
    ///  direction and its middle. Settles in about 4 s at any speed, critically damped, slow
    ///  enough for the truck's 0.7 s steering lag. Shared with the toll guide.
    /// </summary>
    /// <param name="offset">Metres right of the line.</param>
    /// <param name="heading">Radians the line points right of the truck.</param>
    /// <param name="help">Slow help where the truck answers softer than learned; kept by the caller.</param>
    public static float Law(float speed, float offset, float heading, float bend, ref float help, double dt)
    {
        speed = MathF.Max(speed, 8f);
        float a = (Settle / speed) * (Settle / speed), b = Damp * Settle / speed;
        help = Math.Clamp(help - 0.3f * a * offset * (float)dt, -0.003f, 0.003f);
        return bend - a * offset + b * heading + help;
    }

    public static float Lookahead(float speed) => Math.Clamp(2f * speed, 15f, 70f);

    /// <summary>Your indicator with the route gone: lane keep may take over again, to move you over.</summary>
    public void Rearm() { spent = false; toldWhy = false; }
    private bool toldWhy;

    public KeepOut Step(in KeepView v)
    {
        double dt = last > 0 ? Math.Clamp(v.Now - last, 0, 0.2) : 0.05;
        last = v.Now;
        switch (Now)
        {
            case State.Off:
            {
                // Handing the wheel back to lane assist over most of a second: at once, it went from 0.05 to -0.2 to 0.25 (21 Dec 23:58:15).
                if (v.Route && v.Allowed && v.LaneMode && v.Gain != null && v.Speed > 1f && v.Now - handedAt < Handing && MathF.Abs(v.Offset) < 3f)
                {
                    float ours = 0.95f * (1f - (float)((v.Now - handedAt) / Handing));
                    return Drive(v, dt, null) with { Panel = null, Weight = ours / (1f - ours) };
                }
                if (v.Route || v.Alone) { spent = false; toldWhy = false; retries = 0; }
                // Gave up, route still gone: try again after 3 s, then 5, 7, up to 12. Four times, and with the GPS leading on as
                // often as it takes: until 21 Dec it stood there waiting for a blue line that did not come.
                else if (spent && (retries < 4 || v.Resume) && v.Now - spentAt > Math.Min(3 + 2 * retries, 12)) { spent = false; retries++; toldWhy = false; }
                // Not after 10 s any more: a toll can take 30 s, and on 11 Dec the green line was shown but
                // never followed once the route had been gone that long.
                // From a standstill as well, where the whole rig is planned along the line: held after a lost route it had no way back.
                bool creep = v.Planned != null && (v.Resume || v.Asked);
                string? block = v.Alone ? !v.Allowed || !v.LaneMode || v.Gain == null ? "assists are off" : MathF.Abs(v.Offset) > FarAlone ? "no lane anywhere near"
                        : MathF.Abs(v.Heading) > 1f ? "pointing away from the lane" : v.LaneLeft < 0.3f * Lookahead(v.Speed) ? $"only {v.LaneLeft:F0} m of lane known ahead" : null
                    : spent ? "it gave up earlier and waits for the route" : v.Route ? null : !v.Allowed ? "assists are off"
                    : !v.LaneMode ? "driving mode has no lane steering" : v.SinceRoute > 120 && !v.Resume && !v.Asked ? "route gone for over 2 minutes"
                    : creep ? (MathF.Abs(v.Offset) > HeldLine.FarSlow - 0.5f ? $"{v.Offset:+0.0;-0.0} m off the lane's middle"
                        : MathF.Abs(v.Heading) > 1.1f ? "pointing away from the lane" : v.LaneLeft < 8f ? $"only {v.LaneLeft:F0} m of lane known ahead" : null)
                    : v.Speed < 10f / 3.6f ? null : v.Gain == null ? "steering not learned yet (drive a while with lane assist)"
                    : MathF.Abs(v.Offset) > 2.5f ? $"{v.Offset:+0.0;-0.0} m off the lane's middle"
                    : MathF.Abs(v.Heading) > 35f * MathF.PI / 180f ? "pointing away from the lane"
                    : v.LaneLeft < 0.4f * Lookahead(v.Speed) ? $"only {v.LaneLeft:F0} m of lane known ahead (no lane under you?)" : null;
                if (block != null || v.Route || v.Speed < 10f / 3.6f && !v.Asked && !creep)
                {
                    // Once per route loss, so the diary says why the green line is not being followed.
                    if (block != null && !v.Route && v.SinceRoute > 3 && (v.Speed >= 10f / 3.6f || v.Resume) && !toldWhy)
                    {
                        toldWhy = true;
                        return new KeepOut(null, null, $"Lane keep: not following the map lane: {block}");
                    }
                    return default;
                }
                Now = State.On;
                since = v.Now;
                backAt = -1;
                // From where the wheel is: in a bend, starting from straight ran it wide (19 Dec 12:58:27, wheel at 0.38).
                steer = Math.Clamp(v.GameSteer, -SteerLimit(v.Speed, v.Gain!.Value), SteerLimit(v.Speed, v.Gain!.Value));
                aim = steer;
                wrongFor = help = 0f;
                smooth = v.Curvature;
                closest = was = MathF.Abs(v.Offset);
                leaving = 0f;
                return Drive(v, dt, $"Lane keep: route gone at {v.Speed * 3.6f:F0} km/h, following the map lane " +
                                    $"(learned {v.Gain:F3} per unit, {v.Offset:+0.0;-0.0} m off)");
            }
            case State.On:
                // The route has to stay for a moment: 20 Dec 14:24:47.8 it came back for 0.2 s and ETS2LA jerked the wheel to -0.38 at 168 km/h.
                if (!v.Route) backAt = -1;
                else if (backAt < 0) backAt = v.Now;
                else if (v.Now - backAt >= Steady) { Now = State.Off; handedAt = v.Now; return new KeepOut(null, null, "Lane keep: route back, lane assist steers again"); }
                if (!v.Allowed || !v.LaneMode)
                {
                    // You took over: let go of the wheel at once, never fight you.
                    Now = State.Off;
                    spent = true;
                    return new KeepOut(0f, null, "Lane keep: assists off, let go");
                }
                // Backing up: the truck turns the other way for the same wheel. All three "wrong way" stops on 19 Dec were this.
                if (v.Speed < -0.3f) { Now = State.Off; return new KeepOut(0f, null, "Lane keep: reversing, let go"); }
                closest = MathF.Min(closest, MathF.Abs(v.Offset));
                bool slow = v.Planned != null;     // swinging wide for the trailer takes it off the line on purpose
                string? stop = v.Alone ? MathF.Abs(v.Offset) > FarAlone + 1.5f ? "drifting from the lane" : v.LaneLeft < Lookahead(v.Speed) * 0.2f ? "no lane lines ahead (junction)" : null
                    : !v.Asked && !(v.Resume && MathF.Abs(v.Offset) < 1.5f) && v.Now - since > (MathF.Abs(v.Offset) < 1f ? LongestOnLine : Longest) ? "route still gone"
                    : MathF.Abs(v.Offset) > (slow ? HeldLine.FarSlow : 3f) ? "drifting from the lane"
                    : v.LaneLeft < Lookahead(v.Speed) * 0.3f ? "no lane lines ahead (junction)"
                    : wrongFor > 1.2f && MathF.Abs(v.Offset) > 0.8f || MathF.Abs(v.Offset) > closest + (slow ? 3.5f : 2f) ? "truck turning the wrong way"
                    : null;
                if (stop != null)
                {
                    Now = State.Easing;
                    spent = true;
                    spentAt = v.Now;
                    why = stop;
                    return Ease(v, dt, $"Lane keep: stopped, {stop}. Steer yourself");
                }
                return Drive(v, dt, null);
            case State.Easing:
                if (v.Route || (v.Alone && MathF.Abs(v.Offset) < FarAlone && v.LaneLeft > 0.3f * Lookahead(v.Speed))) { Now = State.Off; return new KeepOut(null, null, null); }
                if (!v.Allowed || !v.LaneMode) { Now = State.Off; return new KeepOut(0f, null, null); }
                return Ease(v, dt, null);
        }
        return default;
    }

    private KeepOut Drive(in KeepView v, double dt, string? note)
    {
        float gain = v.Gain!.Value;
        // Follow the road's own bend, turn towards the lane's direction and back to its middle.
        // All three come from the map, so they do not jitter. Tuned to settle in about 4 s at
        // any speed, critically damped, slow enough for the truck's 0.7 s steering lag.
        float before = help, want = v.Planned ?? Law(v.Speed, v.Offset, v.Heading, v.RoadCurve, ref help, dt);
        // On the way back from far off, the slow help would add up and carry it 2 m past the middle.
        if (v.Alone && MathF.Abs(v.Offset) > 0.8f) help = before * MathF.Max(0f, 1f - (float)dt);
        // Turning clearly the other way from what is asked: count it, and give up if it lasts.
        // Smoothed: the turn rate jitters by about 0.002 per metre on a straight.
        smooth += (v.Curvature - smooth) * (float)dt / 0.8f;
        // Coming back to the line is never the wrong way, whatever the wheel does on the last metre.
        leaving += ((MathF.Abs(v.Offset) - was) / (float)Math.Max(dt, 0.01) - leaving) * (float)dt / 0.4f;
        was = MathF.Abs(v.Offset);
        if (v.Planned != null) wrongFor = 0f;    // turning away first is how a long rig takes a corner
        else if (leaving > -0.05f && MathF.Abs(want) > 0.001f && smooth * want < 0 && MathF.Abs(smooth) > MathF.Abs(want) * 0.3f + 0.0008f)
            wrongFor += (float)dt;
        else wrongFor = MathF.Max(0f, wrongFor - (float)dt);
        float limit = SteerLimit(v.Speed, gain);
        // Evened out over a moment (briefly at speed, where lateness makes it weave), and not moved for less than a hair: small readings go up and down all the time.
        aim += (Math.Clamp(want / gain, -limit, limit) - aim) * MathF.Min(1f, (float)dt / (v.Planned != null ? 0.2f : 0.12f));
        // The hair is thinner the faster you go: at 72 km/h 0.004 of wheel is already half a metre beside the line.
        float hair = MathF.Min(0.004f, 0.1f * limit) * MathF.Min(1f, 36f / MathF.Max(v.Speed * v.Speed, 1f));
        float target = MathF.Abs(aim - steer) < hair ? steer : aim;
        float rate = RateAt(v.Speed);
        steer += Math.Clamp(target - steer, -rate * (float)dt, rate * (float)dt);
        return new KeepOut(steer, "LANE KEEP: following the map lane (no route)", note);
    }

    private KeepOut Ease(in KeepView v, double dt, string? note)
    {
        // Going wrong: let go quickly. Otherwise gently, the road may still bend.
        float rate = why is "truck turning the wrong way" or "drifting from the lane" ? 4 * Rate : Rate;
        steer += Math.Clamp(-steer, -rate * (float)dt, rate * (float)dt);
        if (MathF.Abs(steer) < 0.005f)
        {
            Now = State.Off;
            // One last 0 so the game does not keep the last value we sent.
            return new KeepOut(0f, $"STEER YOURSELF: {why}", note);
        }
        return new KeepOut(steer, $"STEER YOURSELF: {why}", note);
    }
}

/// <summary>Where a lane line is from the truck, as lane keep and the steering limiter need it. Offset 99: no line.</summary>
public readonly record struct LaneSight(float Offset, float Heading, float Bend, float Left)
{
    public static float Length(LanePath lane)
    {
        float length = 0f;
        for (int i = 0; i + 1 < lane.Points.Count; i++)
            length += Vector2.Distance(new(lane.Points[i].X, lane.Points[i].Z), new(lane.Points[i + 1].X, lane.Points[i + 1].Z));
        return length;
    }

    public static LaneSight Of(LanePath? lane, Vector3 front, Vector3 forward, float speed)
    {
        if (lane == null || lane.Locate(front) is not { } here) return new(99f, 1f, 0f, 0f);
        var f = new Vector2(forward.X, forward.Z);
        // The line is made of short straight pieces: its direction taken from one piece jumps at every joint, and the wheel with it
        // (21 Dec 23:48:57: 14 changes of direction in 6 s). Over a few metres either side it turns evenly.
        float reach = Math.Clamp(0.35f * speed, 2.5f, 8f);
        Vector2 Way(float at) => Vector2.Normalize(lane.At(at + reach).Position - lane.At(at - reach).Position);
        Vector2 d1 = Way(here.Along);
        float heading = MathF.Atan2(f.X * d1.Y - f.Y * d1.X, Vector2.Dot(f, d1));
        float length = Length(lane);
        // How it bends just ahead, right positive. Always over 30 m until 21 Dec: in a small street that
        // smears a corner out, and the truck started turning too early and too little.
        float over = Math.Clamp(1.5f * speed, 8f, 30f);
        Vector2 d2 = Way(here.Along + over);
        float bend = MathF.Atan2(d1.X * d2.Y - d1.Y * d2.X, Vector2.Dot(d1, d2)) / over;
        return new(here.Side, heading, bend, length - here.Along);
    }
}

/// <summary>
///  The green line is looked up afresh every tick, and only where the truck is within 1.4 m and 14 degrees of a
///  map lane. With the route gone that let it vanish in a bend or jump to the lane beside, and lane keep
///  gave up on the spot as "drifting" (20 Dec 14:32:50: 0.1 m off, 0.1 s later "drifting"). This holds on to the line
///  the truck is on until it ends, the truck has really left it, or your indicator asks for another.
/// </summary>
public sealed class HeldLine
{
    /// <summary>Metres off the line it still goes back to at low speed. At 3 it gave up four times running in the filling station.</summary>
    public const float FarSlow = 5f;
    private LanePath? kept;
    private int asked;

    public LanePath? Pick(LanePath? live, bool hold, int blink, Vector3 front, Vector3 forward, float speed)
    {
        bool ask = blink != 0 && blink != asked;
        asked = blink;
        if (!hold)
        {
            if (live != null) kept = live;
            return live;
        }
        if (kept == null || (ask && live != null)) return kept = live;
        var at = LaneSight.Of(kept, front, forward, speed);
        float far = speed < Swing.Fastest ? FarSlow : 3f;
        if (MathF.Abs(at.Offset) > far || MathF.Abs(at.Heading) > (speed < Swing.Fastest ? 1.2f : MathF.PI / 4) || at.Left < 0.4f * LaneKeep.Lookahead(speed))
        {
            if (live != null || at.Left <= 0f || MathF.Abs(at.Offset) > far) kept = live;
            return kept;
        }
        // More than 3 m off and squarely in another lane: that is where you are now.
        if (live != null && MathF.Abs(at.Offset) > 3f && LaneSight.Of(live, front, forward, speed) is { Offset: < 1f and > -1f, Heading: < 0.35f and > -0.35f }) return kept = live;
        // The same road, seen further: take the new one.
        if (live != null && Same(kept, live, MathF.Min(at.Left, 60f))) kept = live;
        return kept;
    }

    private static bool Same(LanePath a, LanePath b, float ahead)
    {
        for (float d = 0f; d <= ahead; d += 5f)
        {
            var (p, _) = b.At(d);
            if (LanePath.ToLine(a.Points, new Vector3(p.X, 0, p.Y)) > 0.7f) return false;
        }
        return true;
    }
}
