namespace CrossTraffic;

/// <summary>What the limiter sees this tick. Offset 99: no lane under you.</summary>
public readonly record struct GuardView(
    double Now, bool Enabled, bool Allowed, bool Busy, bool YouAct, float Speed, float GameSteer, float? Gain,
    float Offset, float Heading, float Bend,
    float? Demand = null,      // what lane assist itself asks for, seen also while this holds the wheel; null = it asks nothing
    bool Alone = false);       // nobody steers and lane keep has no lane to follow: hold it straight, slow down

/// <summary>Steer null: send nothing. Pedal above 0 brakes.</summary>
public readonly record struct GuardOut(float? Steer, float Pedal, string? Panel, string? Note, bool Owns);

/// <summary>
///  13 Dec 12:21: at 101 km/h a new route came in with a right turn 70 m ahead and ETS2LA's steering went from
///  straight to full lock in 0.4 s (turn rate 0.06 to 0.79 rad/s): the truck spun and was wrecked. Nothing a
///  truck at speed should ever be asked to do. This watches the wheel the game shows; when the steering asks
///  for far more sideways force than a road needs it takes the wheel (above lane assist), holds the lane the
///  map shows, or the last calm steering, limited to what the truck can take. Lets go as soon as what ETS2LA
///  asks for is sane again, when you steer, or once slow. Only when the demand lasts does it slow down, gently.
///  (20 Dec: 7 trips, most of them a jerk of 0.2 s as a new route or lane change came in. It braked 0.5 from 168
///  to 29 km/h each time, about 10 m/s²; the rig swung round under it, and at 14:27:42 hit something.)
///  Only above 50 km/h and only while the assists steer: turning at a junction is none of its business.
/// </summary>
public class SteerGuard
{
    public const float MinSpeed = 14f;        // m/s (50 km/h): slower than this the steering is left alone
    public const float TripLateral = 10f;     // m/s² of sideways force asked for before it steps in
    public const float HoldLateral = 5f;      // m/s² it allows while holding
    public const float ReleaseSpeed = 8.5f;   // m/s (30 km/h): slow enough to take the turn
    public const float CalmLateral = 7f;      // m/s²: ETS2LA asking for no more than this may have the wheel back
    public const float Brake = 0.12f;         // measured: about 3.5 m/s² with this truck; 0.5 is 10
    public const double Longest = 15, Calm = 0.3, Patience = 0.4;
    private const float Rate = 1.5f;          // steering units a second while holding
    private const float FallbackGain = 0.1f;  // only to size the limit while the truck's steering is not learned

    public enum State { Idle, Holding }
    public State Now { get; private set; }
    public string Status { get; private set; } = "";

    private double last, since, overSince = -1, coolUntil, calmSince = -1;
    private bool braking;
    private float steer, calm, help;

    /// <summary>Largest steering that keeps the sideways force under this at this speed.</summary>
    public static float Cap(float speed, float? gain, float lateral) =>
        Math.Clamp(lateral / (MathF.Max(speed, 1f) * MathF.Max(speed, 1f) * MathF.Abs(gain ?? FallbackGain)), 0.02f, 1f);

    public GuardOut Step(in GuardView v)
    {
        double dt = last > 0 ? Math.Clamp(v.Now - last, 0, 0.2) : 0.05;
        last = v.Now;
        GuardOut o = Core(v, dt);
        Status = Now == State.Holding ? braking ? "holding the wheel, slowing down" : "holding the wheel"
               : !v.Enabled ? "off"
               : !v.Allowed ? "off: assists not engaged"
               : v.Busy ? "another steering helper has the wheel"
               : v.YouAct ? "you are steering"
               : v.Speed < MinSpeed ? "ready (above 50 km/h)"
               : "watching the steering";
        return o;
    }

    private GuardOut Core(in GuardView v, double dt)
    {
        if (Now == State.Idle)
        {
            if (!v.Enabled || !v.Allowed || v.Busy || v.YouAct || v.Speed < MinSpeed || v.Now < coolUntil)
            {
                overSince = -1;
                return default;
            }
            if (v.Alone)
            {
                Now = State.Holding;
                (since, calmSince, braking, help) = (v.Now, -1, true, 0f);
                calm = steer = Math.Clamp(v.GameSteer, -Cap(v.Speed, v.Gain, HoldLateral), Cap(v.Speed, v.Gain, HoldLateral));
                return Hold(v, dt, $"Steering limiter: nobody is steering at {v.Speed * 3.6f:F0} km/h and there is no lane to follow: holding the wheel, slowing down");
            }
            float trip = Cap(v.Speed, v.Gain, TripLateral);
            float demand = MathF.Abs(v.GameSteer);
            if (demand < trip)
            {
                overSince = -1;
                calm = v.GameSteer;                                 // the last steering that was fine
                return default;
            }
            if (overSince < 0) overSince = v.Now;
            if (v.Now - overSince < 0.1 && demand < 2.5f * trip) return default;   // once more before believing it

            Now = State.Holding;
            since = v.Now;
            calmSince = -1;
            braking = false;
            steer = calm;
            help = 0f;
            float lateral = demand * MathF.Abs(v.Gain ?? FallbackGain) * v.Speed * v.Speed;
            return Hold(v, dt, $"Steering limiter: ETS2LA steered {v.GameSteer:+0.00;-0.00} at {v.Speed * 3.6f:F0} km/h " +
                               $"(about {lateral:F0} m/s² sideways), holding the wheel");
        }

        if (!v.Enabled || !v.Allowed || v.YouAct) return Release(v, 3, "you took over, let go");
        if (v.Busy) return Release(v, 0, "another steering helper took the wheel");
        if (!v.Alone && v.Now - since > Longest) return Release(v, 3, "15 s, handing the steering back");
        // With nobody to hand it to, down to a standstill and there it stays: cruise control would only speed up again, unsteered.
        if (v.Speed < ReleaseSpeed && !v.Alone) return Release(v, 0, $"slowed to {v.Speed * 3.6f:F0} km/h, steering handed back");
        bool fits = !v.Alone && MathF.Abs(v.Demand ?? 0f) <= Cap(v.Speed, v.Gain, CalmLateral);
        if (!fits) calmSince = -1;
        else if (calmSince < 0) calmSince = v.Now;
        else if (v.Now - calmSince >= Calm)
            return Release(v, 0, $"ETS2LA's steering is calm again after {v.Now - since:F1} s{(braking ? $", slowed to {v.Speed * 3.6f:F0} km/h" : ", did not brake")}, handed back");
        string? note = null;
        if (!fits && !braking && v.Now - since >= Patience)
        {
            braking = true;
            note = v.Demand == null ? "Steering limiter: ETS2LA has stopped steering, slowing down gently" : $"Steering limiter: ETS2LA still asks for {v.Demand:+0.00;-0.00}, slowing down gently";
        }
        return Hold(v, dt, note, fits);
    }

    private GuardOut Hold(in GuardView v, double dt, string? note, bool fits = false)
    {
        float cap = Cap(v.Speed, v.Gain, HoldLateral);
        float target = Math.Clamp(calm, -cap, cap);
        if (v.Gain is float gain && MathF.Abs(v.Offset) < 50f)
        {
            // The map's lane when it is under us: its bend, its direction, its middle (as lane keep does).
            float want = LaneKeep.Law(v.Speed, v.Offset, v.Heading, v.Bend, ref help, dt);
            target = Math.Clamp(want / gain, -cap, cap);
        }
        steer += Math.Clamp(target - steer, -Rate * (float)dt, Rate * (float)dt);
        steer = Math.Clamp(steer, -cap, cap);
        return braking && !fits
            ? new GuardOut(steer, Brake, "STEERING LIMITER: wheel held, slowing down. Steer to take over", note, true)
            : new GuardOut(steer, 0f, "STEERING LIMITER: wheel held. Steer to take over", note, true);
    }

    private GuardOut Release(in GuardView v, double cool, string why)
    {
        Now = State.Idle;
        coolUntil = v.Now + cool;
        overSince = -1;
        return new GuardOut(null, 0f, null, $"Steering limiter: {why}", false);
    }
}
