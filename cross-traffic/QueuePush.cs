using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  The map only calls it your lane while the front is within 1.4 m of the line and points along it, so a
///  push swinging the cab out loses it after a moment (13 Dec 11:55: "lost the lane under you" 1.5 s in).
///  This keeps the lane you had, and measures against it for the whole push; standing still and losing it,
///  it keeps using the last one for up to 30 s while you are still beside it.
/// </summary>
public sealed class LaneMemory
{
    private LanePath? kept;
    private double at;

    public LanePath? Pick(LanePath? live, bool pushing, double now, Vector3 where)
    {
        if (!pushing && live != null) { kept = live; at = now; return live; }
        if (kept == null) return live;
        if (pushing) return kept;
        return now - at < 30 && kept.Locate(where) is { } s && MathF.Abs(s.Side) < 3.5f ? kept : null;
    }
}

/// <summary>A vehicle as seen from your front bumper: metres ahead and right of it, its speed along your heading.</summary>
public readonly record struct PushCar(float Ahead, float Right, float Speed, float Length);

/// <summary>What the queue push sees this tick.</summary>
public readonly record struct PushView(
    double Now, bool Allowed, bool Enabled, float Speed, float? Gain, bool YouAct, float RigLength,
    float Offset,          // metres your front is right of your own lane's middle (99: lane unknown)
    float Heading,         // radians your lane points right of the truck
    float Bend,            // 1/m the lane bends just ahead, right positive
    IReadOnlyList<PushCar> Cars,
    float Junction = 999f, // metres to the next junction on the route (999: none)
    bool Lights = false);  // a working traffic light within 100 m ahead: the queue is its red light, not a dead lane

/// <summary>Pedal: above 0 brakes, below 0 is throttle. Steer null: leave it to lane assist.</summary>
public readonly record struct PushOut(float? Steer, float Pedal, string? Panel, string? Note, bool Owns);

/// <summary>
///  Stuck in a dead lane while the lane to the left still moves (12 Dec 16:10: a standing queue in
///  your lane, the left lane at 22 km/h with 20 m between cars, lane assist and cruise control
///  waiting for ever). Two parts:
///  1. Stand-off: coming up to a stopped vehicle in your lane while the left lane flows, it stops
///     about 9 m short instead of 3, because a rig cannot swing out of a 3 m gap.
///  2. Push: stopped there for a few seconds, it noses the cab across into the left lane at a crawl
///     as soon as no car is level with the cab, and keeps going whether or not the traffic there
///     gives way (the left lane has the right of way; this is the Mad Max part). It steers on its
///     own channel above lane assist and lets go once the whole rig is across or you act.
///  Left lane only (right-hand traffic).
/// </summary>
public class QueuePush
{
    public const float StopShort = 9f;        // m before the stopped vehicle's rear
    public const float MinRoom = 6.5f;        // m needed ahead to swing out
    public const double Patience = 5;         // s stopped before pushing
    public const float Crawl = 1.6f;          // m/s while pushing
    public const float MaxSteer = 0.7f, Rate = 1.5f;
    private const float Reach = 4.5f;         // m ahead the steering aims: short, to swing out within a few metres
    private const float Gentle = 0.9f;        // m/s² the stand-off is planned around
    private const double Longest = 40;        // s a push may take

    private const double StayLongest = 90;    // s it holds the new lane at most

    public enum State { Idle, Pushing, Staying, Easing }
    public State Now { get; private set; }

    public const float FastLane = 45f / 3.6f;  // the left lane at this or more: a cab at a crawl has no business there
    private double oppAt = -100, fastAt = -100;
    private double last, flowAt = -100, stoppedAt = -1, since, cooldownUntil, blockedAt = -1, doneAt = -1, stayFrom, clearSince = -1;
    private float steer, width = 4f;
    private bool toldRoom, toldWait;
    private string why = "";

    public static bool Left(PushCar c) => c.Right is < -2.2f and > -7.5f;

    /// <summary>
    ///  A car in the lane on the left coming towards you. 15 Dec 19:33: that lane was oncoming (cars at -5 to -10 m/s along
    ///  the truck's heading) and the push nosed into it, because a same-way car had passed there seconds before.
    /// </summary>
    public static bool Opposing(PushCar c) => c.Right is < -1.0f and > -9f && c.Speed < -1.5f && c.Ahead is > -15f and < 80f;
    public static bool AnyOpposing(IReadOnlyList<PushCar> cars)
    {
        foreach (var c in cars) if (Opposing(c)) return true;
        return false;
    }
    private static bool InLane(PushCar c) => MathF.Abs(c.Right) < 1.7f;
    private static float Rear(PushCar c) => c.Ahead - c.Length / 2f;

    /// <summary>Gap from your front to the rear of the nearest stopped vehicle in your lane, or null.</summary>
    public static float? Blocker(IReadOnlyList<PushCar> cars)
    {
        float? best = null;
        foreach (var c in cars)
            if (InLane(c) && MathF.Abs(c.Speed) < 0.5f && Rear(c) is > -0.5f and < 60f && (best == null || Rear(c) < best))
                best = Rear(c);
        return best;
    }

    /// <summary>
    ///  A slow or stopped vehicle in the lane we came from, level with the rig or just ahead of it.
    ///  Until none is left, ETS2LA's route (which still runs in that lane) must not take the wheel back.
    /// </summary>
    public static bool QueueBeside(PushCar c, float rigLength) =>
        c.Right is > 2.2f and < 7.5f && MathF.Abs(c.Speed) < 2.5f
        && c.Ahead + c.Length / 2f > -(rigLength + 4f) && c.Ahead - c.Length / 2f < 10f;

    public static bool QueueLeft(IReadOnlyList<PushCar> cars, float rigLength)
    {
        foreach (var c in cars) if (QueueBeside(c, rigLength)) return true;
        return false;
    }

    /// <summary>No car level with the cab or about to be, in the left lane.</summary>
    public static bool CabFree(IReadOnlyList<PushCar> cars, float cab = 6f)
    {
        foreach (var c in cars)
        {
            if (!Left(c)) continue;
            float front = c.Ahead + c.Length / 2f, rear = c.Ahead - c.Length / 2f;
            // Level with the cab. A car further back is let come: the left lane has the right of way, but it
            // brakes for a nose in its way, and waiting for a gap that long never comes at 20 m between cars.
            if (front > -cab && rear < 5f) return false;
        }
        return true;
    }

    private void Reset()
    {
        stoppedAt = -1;
        toldRoom = toldWait = false;
    }

    /// <summary>One line on what it is doing or why it is not, for the windows.</summary>
    public string Status { get; private set; } = "";

    public PushOut Step(in PushView v)
    {
        PushOut o = Core(v);
        Status = Describe(v, o);
        return o;
    }

    private string Describe(in PushView v, in PushOut o)
    {
        if (Now == State.Pushing) return o.Panel is { } p ? p.Replace("QUEUE PUSH: ", "pushing: ") : "pushing";
        if (Now == State.Idle && v.Enabled && v.Allowed && !v.YouAct)
        {
            if (v.Lights) return "traffic light ahead: the light decides, not a dead lane";
            if (v.Now - oppAt < 30) return "left lane has oncoming traffic: not pushing";
            if (v.Now - fastAt < 15) return "left lane is fast: not pushing into it";
        }
        if (Now == State.Staying) return QueueLeft(v.Cars, v.RigLength)
            ? "holding the left lane: queue still beside the rig" : "holding the left lane: queue passed, letting go";
        if (Now == State.Easing) return "letting go";
        if (!v.Enabled) return "off (switch, or toll guide has the wheel)";
        if (!v.Allowed) return "off: assists not engaged";
        if (v.YouAct) return "you are driving";
        if (v.Gain == null) return "learning the truck's steering";
        if (v.Offset > 50f) return "no map lane under you";
        if (v.Now < cooldownUntil) return $"resting {cooldownUntil - v.Now:F0} s";
        float? gap = Blocker(v.Cars);
        if (gap is not float g) return "watching: no stopped vehicle in your lane";
        if (v.Now - flowAt >= 15) return "watching: left lane is not moving";
        if (o.Panel is { } panel) return panel.Replace("QUEUE: ", "");
        if (g < MinRoom && v.Speed is > -0.3f and < 0.3f) return $"too close to swing out ({g:F1} m)";
        return $"stopped vehicle {g:F0} m ahead, left lane moving";
    }

    private PushOut Core(in PushView v)
    {
        double dt = last > 0 ? Math.Clamp(v.Now - last, 0, 0.2) : 0.05;
        last = v.Now;

        // Is the left lane flowing? Seen at some point in the last 15 s (a gap in the cars is not a stop).
        var left = v.Cars.Where(Left).ToList();
        if (left.Any(c => c.Speed > 2f)) flowAt = v.Now;
        if (AnyOpposing(v.Cars)) oppAt = v.Now;
        if (left.Any(c => c.Speed > FastLane)) fastAt = v.Now;
        bool oncoming = v.Now - oppAt < 30;      // something came at us in that lane lately: it is not ours to use
        bool flow = v.Now - flowAt < 15 && !oncoming && v.Now - fastAt >= 15;
        float? gap = Blocker(v.Cars);

        switch (Now)
        {
            case State.Idle:
            {
                if (!v.Enabled || !v.Allowed || v.YouAct || v.Gain == null || v.Offset > 50f || v.Now < cooldownUntil
                    || v.Lights || oncoming || gap is not float g || !flow)
                {
                    Reset();
                    return default;
                }
                // A vehicle in your lane that moves again, or a left lane that is stopped too: not a dead lane.
                if (v.Speed > 0.3f)
                {
                    stoppedAt = -1;
                    if (g <= StopShort + 1f) return default;
                    float room = g - StopShort;
                    float limit = MathF.Sqrt(2f * Gentle * MathF.Max(room - 2f, 0f));
                    if (v.Speed <= limit + 0.5f && room > 15f) return default;   // cruise control drives until it matters
                    float pedal = room <= 1f ? 0.4f
                        : Math.Clamp(0.1f + (v.Speed - limit) * 0.1f, 0.05f, MathF.Max(0.25f, MathF.Min(0.6f, v.Speed * v.Speed / (2f * MathF.Max(room - 2f, 1f)) / 6f)));
                    if (v.Speed <= limit + 0.3f) pedal = 0.01f;                   // coasting, cruise control held off
                    string note = !toldWait ? $"Queue push: stopped vehicle {g:F0} m ahead, left lane moving: stopping {StopShort:F0} m short to have room to swing out" : null!;
                    toldWait = true;
                    return new PushOut(null, pedal, "QUEUE: stopping short, room to swing out", note, true);
                }
                if (v.Speed < -0.3f) { Reset(); return default; }

                // Stopped.
                if (g < MinRoom)
                {
                    if (!toldRoom)
                    {
                        toldRoom = true;
                        return new PushOut(null, 0f, null, $"Queue push: only {g:F1} m to the vehicle ahead, too close to swing out; back up or steer yourself", false);
                    }
                    return default;
                }
                if (stoppedAt < 0) stoppedAt = v.Now;
                if (v.Now - stoppedAt < Patience)
                    return new PushOut(null, 0.35f, "QUEUE: waiting a moment, then pushing into the left lane", null, true); // holds the truck against cruise control creeping up
                if (!CabFree(v.Cars))
                    return new PushOut(null, 0.35f, "QUEUE: waiting for a gap beside the cab", null, true);

                var lane = left.Where(c => c.Speed > 2f).Select(c => -c.Right).OrderBy(x => x).ToList();
                width = lane.Count > 0 ? Math.Clamp(lane[lane.Count / 2], 3.2f, 5f) : 4f;
                Now = State.Pushing;
                since = v.Now;
                steer = 0f;
                blockedAt = doneAt = -1;
                return Push(v, dt, g, $"Queue push: nosing into the left lane ({width:F1} m over), {g:F0} m of room, left lane moving");
            }
            case State.Pushing:
            {
                if (!v.Allowed || !v.Enabled || v.Gain == null) return Ease(v, "off", "Queue push: off, let go");
                if (v.YouAct) return Ease(v, "you", "Queue push: you took over, let go");
                if (AnyOpposing(v.Cars)) return Ease(v, "oncoming", "Queue push: oncoming traffic in that lane, let go. Steer yourself");
                if (v.Now - since > Longest) return Ease(v, "too long", "Queue push: not across after 40 s, let go. Steer yourself");
                if (MathF.Abs(v.Offset) > 50f) return Ease(v, "lane lost", "Queue push: lost the lane under you, let go");
                return Push(v, dt, gap, null);
            }
            case State.Staying:
            {
                // Across, but ETS2LA's route still runs in the lane we left (it signalled right 4 s into the push on
                // 15 Dec and steered back at once, next to the queue). Keep to this lane until that queue is passed.
                if (!v.Allowed || !v.Enabled || v.Gain == null) return Ease(v, "off", "Queue push: off, let go");
                if (v.YouAct) return Ease(v, "you", "Queue push: you took over, let go");
                if (AnyOpposing(v.Cars)) return Ease(v, "oncoming", "Queue push: oncoming traffic in that lane, let go");
                if (MathF.Abs(v.Offset) > 50f) return Ease(v, "lane lost", "Queue push: lost the lane under you, let go");
                if (v.Now - stayFrom > StayLongest) return Ease(v, "too long", "Queue push: still holding the lane after 90 s, let go");
                if (v.Junction < 60f) return Ease(v, "", $"Queue push: junction {v.Junction:F0} m ahead, steering handed back to the route");
                bool beside = QueueLeft(v.Cars, v.RigLength);
                if (beside) clearSince = -1;
                else if (clearSince < 0) clearSince = v.Now;
                if (!beside && v.Now - clearSince > 1.5) return Ease(v, "", "Queue push: queue passed, steering handed back to the route");
                Aim(v, dt);
                return new PushOut(steer, 0f, "QUEUE PUSH: holding the left lane until the queue is passed", null, false);
            }
            case State.Easing:
            {
                if (!v.Allowed || v.YouAct) { Now = State.Idle; return new PushOut(0f, 0f, null, null, false); }
                steer += Math.Clamp(-steer, -2f * (float)dt, 2f * (float)dt);
                if (MathF.Abs(steer) < 0.005f)
                {
                    Now = State.Idle;
                    return new PushOut(0f, 0f, null, null, false); // one last 0: the game keeps the last value
                }
                return new PushOut(steer, 0f, null, null, false);
            }
        }
        return default;
    }

    // Steering towards the middle of the left lane: where the cab is against it, and how it points.
    private void Aim(in PushView v, double dt)
    {
        float e = v.Offset + width;                                   // metres right of the target line
        float aim = Math.Clamp(MathF.Atan2(e, Reach), -0.7f, 0.7f); // lane points this far right of the truck, at best
        float want = v.Bend + (2f / Reach) * (v.Heading - aim);       // curvature, right positive
        float target = Math.Clamp(want / v.Gain!.Value, -MaxSteer, MaxSteer);
        steer += Math.Clamp(target - steer, -Rate * (float)dt, Rate * (float)dt);
    }

    private PushOut Push(in PushView v, double dt, float? gap, string? note)
    {
        Aim(v, dt);
        float across = -v.Offset;                                     // metres the cab has moved left

        // Pace and the vehicle ahead: it must not go through the stopped one while the cab is still beside it.
        bool beside = across < 2.9f;
        float pedal;
        if (gap is float g && beside && g < 1.0f)
        {
            if (blockedAt < 0) blockedAt = v.Now;
            if (v.Now - blockedAt > 6) return Ease(v, "boxed", "Queue push: no room to get past, let go. Steer yourself");
            pedal = 0.5f;                                             // hold: the cab would hit it
        }
        else if (!CabFree(v.Cars, 3f) && across < 3.4f && across > 0.8f && v.Speed > 0.2f)
            pedal = 0.4f;                                             // a car is right at the nose: let it by
        else
        {
            blockedAt = -1;
            pedal = v.Speed > Crawl + 0.7f ? 0.2f
                  : v.Speed < Crawl - 0.3f ? -Math.Clamp(0.1f + (Crawl - v.Speed) * 0.15f, 0.08f, 0.35f)
                  : 0.01f;
        }

        // Across: keep the line for the length of the rig, then let go.
        if (across >= width - 0.8f && MathF.Abs(v.Heading) < 0.15f)
        {
            if (doneAt < 0) doneAt = v.Now;
            if (v.Now - doneAt > Math.Min(v.RigLength / MathF.Max(v.Speed, 1f), 10f))
            {
                Now = State.Staying;
                stayFrom = v.Now;
                clearSince = -1;
                return new PushOut(steer, 0f, "QUEUE PUSH: in the left lane, holding it until the queue is passed",
                                   "Queue push: in the left lane, holding it until the queue beside you is passed", false);
            }
        }
        string panel = across < width - 0.8f ? $"QUEUE PUSH: nosing in, {across:F1} of {width:F1} m across" : "QUEUE PUSH: in the left lane, pulling the trailer over";
        return new PushOut(steer, pedal, panel, note, true);
    }

    private PushOut Ease(in PushView v, string reason, string note)
    {
        Now = State.Easing;
        cooldownUntil = v.Now + (reason is "" or "you" ? 15 : 40);
        stoppedAt = -1;
        why = reason;
        return new PushOut(steer, 0f, null, note, false);
    }
}
