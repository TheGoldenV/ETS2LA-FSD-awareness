namespace CrossTraffic;

/// <summary>What the route hold sees this tick.</summary>
public readonly record struct HoldView(
    double Now,
    bool Allowed,          // assists on, in a mode where the route steers (not cruise control alone)
    bool Route,            // Pathfinding has a route
    bool EverHadRoute,     // it has had one since ETS2LA started
    float Speed,           // m/s
    bool LaneKeepSteers,   // the lane keep fallback is steering along the map lane
    bool TollGuideSteers,  // the toll guide has the wheel
    bool YouSteer,         // your own steering input this tick
    bool Kickdown);        // your throttle fully down this tick

/// <summary>Brake to apply (0: none), the panel line, and a line for the diary.</summary>
public readonly record struct HoldOut(float Brake, string? Panel, string? Note);

/// <summary>
///  Pathfinding drops the route when the truck strays from it inside a junction, and cannot start
///  a new one until the truck is out on a road. With no route nothing steers, yet cruise control
///  still drives: on 10 Dec at 23:04 it took a truck standing in a junction from 0 to 47 km/h with
///  the wheel untouched, into the car alongside. So when the route goes at town speed and nobody
///  steers, stop the truck and hold it until the route is back or you take over: steer, or put
///  the throttle fully down. Inside a junction the route only comes back once the truck is out,
///  so there it holds until you act.
///  Faster than that it does nothing: going straight on the motorway the route drops for a few
///  seconds all the time (map mods), and braking for that used to stop you dead. Nor does it start
///  above 50 km/h, say once lane keep has carried the truck up to road speed and given up.
/// </summary>
public class RouteHold
{
    public const float Slow = 25f / 3.6f;   // m/s: the route went at or below this
    public const double After = 0.5;        // s without a route first: a re-plan takes a tick or two
    public const float Fastest = 50f / 3.6f; // m/s: never starts holding above this
    public const double YouRecent = 2;      // s: steering this recently means you are driving (keys come in taps)
    public const double KickFor = 0.3;      // s of full throttle: your foot, not a one-tick blip as cruise control's throttle steps
    public const float Firm = 0.3f;         // brake while rolling; at a standstill Pedal makes it a 0.15 hold

    public bool Holding { get; private set; }
    private double lostAt = -1, youAt = -100, kickAt = -1;
    private float lostSpeed;
    private bool spent;                     // you took over: not again until the route is back

    public HoldOut Step(in HoldView v)
    {
        if (v.YouSteer) youAt = v.Now;
        if (!v.Kickdown) kickAt = -1;
        else if (kickAt < 0) kickAt = v.Now;
        if (v.Route || !v.EverHadRoute)
        {
            lostAt = -1;
            spent = false;
            if (!Holding) return default;
            Holding = false;
            return new HoldOut(0f, null, "Route hold: route back, released");
        }
        if (!v.Allowed)
        {
            // Turned back on later, it starts afresh from the speed then.
            lostAt = -1;
            if (!Holding) return default;
            Holding = false;
            return new HoldOut(0f, null, "Route hold: assists or steering off, released");
        }
        if (lostAt < 0) { lostAt = v.Now; lostSpeed = v.Speed; }

        bool youDrive = (kickAt >= 0 && v.Now - kickAt >= KickFor - 1e-3) || v.Now - youAt < YouRecent;
        if (youDrive && !spent)
        {
            // Steering just before the route went, or any time since: yours until the route is
            // back, even if you let go for a moment.
            spent = true;
            if (Holding)
            {
                Holding = false;
                return new HoldOut(0f, null, "Route hold: you took over, released until the route is back");
            }
            return default;
        }
        if (Holding && (v.LaneKeepSteers || v.TollGuideSteers))
        {
            Holding = false;
            return new HoldOut(0f, null, "Route hold: steering again, released");
        }
        if (spent || youDrive || v.LaneKeepSteers || v.TollGuideSteers || lostSpeed > Slow || v.Now - lostAt < After
            || (!Holding && v.Speed > Fastest))
            return default;

        string? note = null;
        if (!Holding)
        {
            Holding = true;
            note = $"Route hold: route lost at {lostSpeed * 3.6f:F0} km/h with nobody steering, " +
                   "stopping and holding the truck. Steer, or press the throttle fully, to drive on";
        }
        return new HoldOut(Firm, "ROUTE LOST: HOLDING. Steer, or full throttle, to drive", note);
    }
}
