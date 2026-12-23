using System.Numerics;
using BlindSpotBeeper;
using ETS2LA.Game;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;

namespace Autonomy;

/// <param name="Curvature">1/m, right positive; null: does not steer.</param>
/// <param name="Speed">m/s to hold; null: none of its business.</param>
public sealed record DutyOut(float? Curvature, float? Speed, bool Press, Spot? Spot, Vector3[] Line, Box[] Ghost, string Status, bool Driving);

/// <summary>
///  Knows where the job ends and gets you there: finds the delivery point, plans a way into the yard and drives it.
///  Presses Enter once and never twice: in the menu that opens the same key means "skip the parking".
///  Also looks along the route for fuel and rest.
/// </summary>
public sealed class ArrivalDuty
{
    private readonly Scenery scenery;
    private readonly ArrivalHelper helper = new(new ArrivalRules { Tries = 1 });
    private readonly TripAdvisor trip = new();
    private volatile SpotIndex? index;
    private volatile string indexStatus = "";
    private bool asked;
    private string? askedFor;
    private volatile Tuple<ulong, ApproachPlan?, string>? planned;
    private volatile bool planning;
    private double planAt = -100, routeAt = -100;
    private ulong lastTime;
    private double timeMoved;
    private IReadOnlyList<RouteStop> stops = Array.Empty<RouteStop>();
    private string leg = "";
    private string why = "";
    private ulong toldFor;

    public ArrivalDuty(Scenery scenery) => this.scenery = scenery;

    public SpotIndex? Index => index;
    public string IndexStatus => indexStatus;
    public TripOut? Trip { get; private set; }

    private static string FileName => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "CrossTrafficEvents", "places.json");

    public void Reset()
    {
        helper.Cancel();
        planned = null;
        planning = false;       // what was asked for may have been dropped
        if (index == null) asked = false;
    }

    // The places on the map: from ETS2LA's own copy of the map, a file from last time, or half a minute of reading.
    private void NeedIndex(Installation game)
    {
        if (scenery.Stamp is not { } stamp || askedFor == stamp && asked) return;
        (asked, askedFor) = (true, stamp);
        index = null;
        scenery.Ask((loader, files) => new Thread(() =>
        {
            try
            {
                var clock = System.Diagnostics.Stopwatch.StartNew();
                indexStatus = "Looking up the places on the map";
                string how = "ETS2LA's map";
                SpotIndex? found = null;
                try { if (game.GetMapData() is { } map) found = SpotIndex.From(map.MapItems.Values.ToArray()); } catch (Exception e) { Logger.Info($"Autonomy: places not from ETS2LA's map: {e.Message}"); }
                if (found == null || found.Companies == 0) (found, how) = (SpotIndex.Load(FileName, stamp), "the saved list");
                if (found == null || found.Companies == 0)
                {
                    how = "the game's files";
                    found = SpotIndex.Scan(files, game.Type == GameType.AmericanTruckSimulator ? "usa" : "europe", default, p => indexStatus = $"Reading the places on the map: {p * 100f:F0} %");
                    if (found.Companies > 0) found.Save(FileName, stamp);
                }
                index = found;
                indexStatus = $"{found.All.Count} places known";
                Logger.Info($"Autonomy: {found.All.Count} places, {found.Companies} companies, from {how} in {clock.Elapsed.TotalSeconds:F1} s");
            }
            catch (Exception e)
            {
                indexStatus = "Places on the map not readable";
                Logger.Warn($"Autonomy: places: {e.Message}");
            }
        }) { IsBackground = true, Priority = ThreadPriority.Lowest, Name = "FSD Awareness: places" }.Start());
    }

    public static RigPart Part(Unit u) => new(new Vector2(u.Origin.X, u.Origin.Z), u.Heading * MathF.Tau, u.Front, u.Rear, u.Hook, u.Axle);

    /// <param name="mayDrive">The assists are on, the switch too, and nothing stronger is at work.</param>
    /// <param name="quietFor">Seconds since your hands or feet last did something.</param>
    public DutyOut? Step(double now, GameTelemetryData data, List<Unit> rig, Installation game, Facts facts, bool mayDrive, double quietFor)
    {
        NeedIndex(game);
        if (index is not { } places || rig.Count == 0) return null;
        // Time in the game stands still in menus that do not report themselves as a pause.
        if (data.simulatedTime != lastTime) (lastTime, timeMoved) = (data.simulatedTime, now);
        bool paused = data.paused || now - timeMoved > 0.4;

        AlongTheWay(now, data, rig[0], places, facts);

        string company = data.configString.compDstId ?? "", city = data.configString.cityDstId ?? "";
        bool loaded = data.specialBool.onJob && data.configBool.isCargoLoaded;
        leg = $"{company}|{city}|{data.configString.cargoId}|{loaded}|{data.specialBool.jobDelivered}";
        var truck = Part(rig[0]);
        MapSpot? goal = loaded && company != "" ? places.Delivery(company, city) : null;
        if (goal == null || Vector2.Distance(truck.Nose, goal.Flat) > 160f) { if (helper.Target != null) helper.Cancel(); planned = null; return null; }
        if (!helper.Begin(goal, leg)) return null;       // dealt with

        float speed = data.truckFloat.speed;
        var o = helper.Step(new ArrivalView(now, truck, speed, paused, quietFor, leg, loaded));
        float away = Vector2.Distance(truck.Nose, goal.Flat);
        if (o.Phase != ArrivalPhase.Done && !paused)
        {
            if (planned is { } p && p.Item1 == goal.Uid) { helper.Use(p.Item2); why = p.Item3; planned = null; }
            // Not from the open road at speed: from where you turn in. And again every few seconds while there is none.
            bool need = helper.Plan == null || o.Replan;
            if (need && !planning && away < 105f && MathF.Abs(speed) < 9f && now - planAt > (o.Replan ? 1 : 3)) Plan(now, rig, goal, facts.Standing);
        }
        if (toldFor != goal.Uid && away < 105f) { toldFor = goal.Uid; Rig.Report($"Arrival: {goal.Label} {away:F0} m away"); }
        if (o.Press) Rig.Report("Arrival: on the mark, pressing Enter");
        bool driving = mayDrive && o.Phase == ArrivalPhase.Driving || mayDrive && o.Phase == ArrivalPhase.Standing;
        string status = o.Status + (helper.Plan == null && why != "" && o.Phase != ArrivalPhase.Done ? $" No way in found yet: {why}." : "");
        return new DutyOut(driving ? o.Bend : null, driving ? o.Speed : null, o.Press && mayDrive, goal.Draw(truck.Nose),
                           helper.Plan?.Line ?? Array.Empty<Vector3>(), helper.Plan is { Swept.Length: > 0 } way ? way.Swept[^1] : Array.Empty<Box>(), status, driving && o.Bend != null);
    }

    private void Plan(double now, List<Unit> rig, MapSpot goal, Box[] standing)
    {
        planning = true;
        planAt = now;
        var parts = rig.Select(Part).ToArray();
        float y = rig[0].Origin.Y;
        Vector2 middle = (parts[0].Nose + goal.Flat) / 2f;
        float radius = Vector2.Distance(parts[0].Nose, goal.Flat) / 2f + 60f;
        // Its own trailer may be among the vehicles that stand still.
        var others = standing.Where(b => !parts.Any(p => Vector2.Distance(p.Box.Centre, b.Centre) < 4f)).ToArray();
        scenery.Ask((loader, _) =>
        {
            try
            {
                var field = scenery.Now is { } scene && scene.Covers(middle, radius) ? scene.Field
                    : ObstacleField.Join(loader.Solids(middle, radius).Where(s => !s.Loose).Select(s => s.Columns).ToList());
                var (plan, reason) = ApproachPlanner.Plan(parts, y, goal, field, SpotIndex.Lanes(loader, middle, radius), others);
                planned = Tuple.Create(goal.Uid, plan, plan == null ? reason : "");
            }
            catch (Exception e) { planned = Tuple.Create(goal.Uid, (ApproachPlan?)null, e.Message); }
            finally { planning = false; }
        });
    }

    // Fuel and rest, every few seconds.
    private void AlongTheWay(double now, GameTelemetryData data, Unit truck, SpotIndex places, Facts facts)
    {
        if (now - routeAt < 5) return;
        routeAt = now;
        float left = data.truckFloat.routeDistance / 1000f;
        stops = facts.Gps.Length > 1 && left > 0.5f ? places.AlongRoute(facts.Gps, new Vector2(truck.Origin.X, truck.Origin.Z), left) : Array.Empty<RouteStop>();
        if (facts.Gps.Length < 2) { Trip = null; return; }
        // routeTime is in game seconds, restStop in game minutes.
        Trip = trip.Step(new TripView(data.truckFloat.fuel, data.truckFloat.fuelAvgConsumption, data.truckFloat.fuelRange, left,
                                      data.truckFloat.routeTime / 60f, data.commonInt.restStop > 0 ? data.commonInt.restStop : null), stops);
        if (Trip.Say != null) Rig.Report($"Trip: {Trip.Say}");
    }
}
