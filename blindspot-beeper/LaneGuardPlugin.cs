using ETS2LA.Game.Output;
using System.Diagnostics;
using System.Numerics;
using System.Reflection;

using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;
using ETS2LA.State;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Postpones Pathfinding's lane change while the lane is occupied, by switching the change
///  off on the planned path and back on once clear. Nothing of Pathfinding is edited.
/// </summary>
public class LaneGuardPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.laneguard",
        Name = "Lane Change Guard",
        Description = "Experimental. Cancels Pathfinding lane changes with too little road left before a junction, and holds one while any lane it crosses is taken beside, behind or ahead of you.",
        Version = "0.6.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 20f;

    private const float LastChance = 30f;   // metres of road left under which it stops delaying
    private const float MinRoom = 40f;      // shortest road a lane change may be made in
    private const double GiveUp = 20;

    // How far along the change is.
    private static readonly FieldInfo? ChangeStart =
        typeof(PlannedItem).GetField("laneChangeStartFactor", BindingFlags.NonPublic | BindingFlags.Instance);

    private readonly HashSet<PlannedItem> held = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private double heldSince = -1, clearSince = -1;
    private int side, lanes = 1;
    private (PlannedItem? Item, int Target) traced;

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Unblock();
        Release(false);
        StopEasing();
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) return;

        List<Unit> rig = Rig.Read(data);
        PlannedPathData? planned = TurnWatch.Path;
        if (rig.Count == 0 || planned == null || !ApplicationState.Current.EnableAssists)
        {
            Unblock();
            Release(false);
            StopEasing();
            return;
        }

        double now = clock.Elapsed.TotalSeconds;
        float speed = Rig.Speed(data);

        Block(planned, rig[0], speed, Rig.Blinker(data));
        if (!junction.Active && CancelUnsafe(planned, rig[0], speed, now)) return;
        junction.Step(planned, rig, speed, data, ChangeStart);
        if (junction.Active) return;
        Trace(planned, rig[0], speed, Rig.Blinker(data));
        // Go by where Pathfinding is actually going to move you: it also changes lanes with no
        // indicator, and can move more than one lane or not the way you indicate.
        var (planSide, planLanes) = Planned(planned, rig[0], speed);
        if (heldSince < 0)
        {
            side = planSide != 0 ? planSide : Rig.Blinker(data);
            lanes = Math.Max(planLanes, 1);
            if (side == 0 || speed < 30f / 3.6f || !Taken(rig, speed, side, lanes) || !CanWait(planned, rig[0])) return;
        }
        else
        {
            if (planSide == side) lanes = Math.Max(lanes, planLanes);
            // Let it go once the lanes have stayed clear for a moment.
            if (Taken(rig, speed, side, lanes)) clearSince = -1;
            else if (clearSince < 0) clearSince = now;
            if (clearSince >= 0 && now - clearSince >= 1) { Release(true); return; }
            if (now - heldSince > GiveUp) { Release(false); return; } // stay in your lane
        }

        int newly = 0;
        foreach (var item in planned.PlannedPath.ToArray())
        {
            if (item.targetLaneIndex == 0 || !item.allowedToLaneChange) continue; // 0: no change planned
            item.allowedToLaneChange = false;
            held.Add(item);
            newly++;
        }
        if (newly == 0 || heldSince >= 0) return;

        heldSince = now;
        clearSince = -1;
        Rig.GuardHolding = true;
        string reason = Rig.Occupied(rig, speed, side, lanes: lanes) ? "Vehicle beside or behind you" : "Slower or oncoming vehicle ahead in that lane";
        Rig.Report($"Lane guard: holding the change {(side < 0 ? "left" : "right")}: {reason.ToLowerInvariant()}");
        Say("Lane change waiting", reason);
    }

    // Beside or behind you, or ahead and about to be in your way.
    private static bool Taken(List<Unit> rig, float speed, int side, int lanes)
    {
        if (Rig.Occupied(rig, speed, side, lanes: lanes)) return true;
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return false;

        Unit truck = rig[0];
        var cars = new List<LaneCar>();
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero) continue;
            float theirs = Rig.Oncoming(vehicle.id, truck) ? -MathF.Abs(vehicle.speed) : vehicle.speed;
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
            {
                if (part.Position == Vector3.Zero || MathF.Abs(part.Position.Y - truck.Origin.Y) > Geometry.MaxHeightMetres) continue;
                var (along, across) = truck.ToLocal(part.Position);
                if (across * side >= 2f && across * side <= Geometry.SideReach(lanes) - 1.5f && along < 200f)
                    cars.Add(new LaneCar(along, part.Size.Z, theirs));
            }
        }
        return MergePlanner.Ahead(truck.Front, speed, cars) || ChangeMath.TooClose(truck.Front, speed, cars.Select(c => (c.Along, c.Length, c.Speed)));
    }

    // Where Pathfinding is about to move you, if it will within a few seconds. Side 0 if not.
    private static (int Side, int Lanes) Planned(PlannedPathData planned, Unit truck, float speed)
    {
        try
        {
            float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength, start = 0f;
            foreach (var item in planned.PlannedPath.ToArray())
            {
                if (start - here > MathF.Max(80f, speed * 5f)) break;
                var change = Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction);
                // One switched off, by us or for good, is not about to happen.
                if (change.Side != 0 && item.allowedToLaneChange) return change;
                start += item.GetLength();
            }
        }
        catch { } // the path can change under us
        return (0, 0);
    }

    // One line per change as it comes up, so a bad one can be looked into afterwards.
    private void Trace(PlannedPathData planned, Unit truck, float speed, int blinker)
    {
        try
        {
            PlannedItem? item = planned.PlannedPath.FirstOrDefault();
            if (item == null || item.targetLaneIndex == 0 || !item.allowedToLaneChange) return;
            if (ReferenceEquals(item, traced.Item) && item.targetLaneIndex == traced.Target) return;
            traced = (item, item.targetLaneIndex);

            var change = Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction);
            if (change.Side == 0) return;

            var near = new List<string>();
            foreach (var vehicle in TrafficProvider.Current.GetCurrentTrafficData()?.vehicles.ToArray() ?? [])
            {
                if (vehicle.Position == Vector3.Zero || MathF.Abs(vehicle.Position.Y - truck.Origin.Y) > Geometry.MaxHeightMetres) continue;
                var (along, across) = truck.ToLocal(vehicle.Position);
                if (MathF.Abs(across) <= 14f && along is > -60f and < 100f)
                    near.Add($"{vehicle.id}: {along:F0} ahead, {across:F0} right, {vehicle.speed * 3.6f:F0} km/h");
            }
            Rig.Report($"Lane guard: {DateTime.Now:HH:mm:ss} change from lane {item.laneIndex} to {item.targetLaneIndex}, " +
                        $"{change.Lanes} to the {(change.Side < 0 ? "left" : "right")}, at {speed * 3.6f:F0} km/h, " +
                        $"indicator {(blinker == 0 ? "off" : blinker < 0 ? "left" : "right")}. Near: {(near.Count == 0 ? "nothing" : string.Join("; ", near))}");
            if (change.Lanes > 1) Say($"{change.Lanes} lanes to the {(change.Side < 0 ? "left" : "right")}", "ETS2LA is crossing them in one go. Check your mirrors");
        }
        catch { } // the path or traffic can change under us
    }

    private double cancelledAt = -10;

    private readonly HashSet<PlannedItem> blocked = new();
    private bool changing, changed;     // what this one indication has done so far
    private (PlannedItem? Item, int Lane) onset;

    // Switched off on the path beforehand, since Pathfinding can carry a change out before we
    // see it: on pieces too short to make it in, and after one change per indication.
    private void Block(PlannedPathData planned, Unit truck, float speed, int blinker)
    {
        try
        {
            var items = planned.PlannedPath.ToArray();
            bool wants = items.Length > 0 && items[0].targetLaneIndex != 0;
            PlannedItem? under = items.FirstOrDefault();
            if (blinker == 0) { changing = changed = false; onset = default; }
            else
            {
                if (onset.Item == null && under != null) onset = (under, under.laneIndex);
                // Done: the lane asked for has gone, or the lane you are in has moved.
                bool made = changing && !wants
                            || under != null && ReferenceEquals(under, onset.Item) && under.laneIndex != onset.Lane;
                if (wants) changing = true;
                if (made && !changed)
                {
                    changed = true;
                    Rig.Report("Lane guard: one change made, ignoring the rest of this indication");
                }
                // A further one is dropped outright, or it would run once the indicator goes off.
                // Not one the junction ahead needs: dropping that only brings it back later, shorter.
                else if (changed && wants && !(items.Length > 1 && items[1].prefabPath != null)) under!.targetLaneIndex = 0;
            }

            float needed = MathF.Max(MinRoom, speed * 3f);
            for (int i = 0; i < items.Length; i++)
            {
                PlannedItem item = items[i];
                if (item.prefabPath != null) continue;

                float length = item.GetLength(), room = length, gone = 0f;
                if (i == 0)
                {
                    float at = item.GetFactorFor(truck.Origin);
                    room = ((int)item.direction == 1 ? at : 1f - at) * length;
                    if (ChangeStart?.GetValue(item) is float start && !float.IsNaN(start))
                        gone = MathF.Abs(at - start) * length;
                }
                if (gone > 5f) continue; // under way: stopping it now would swerve too
                // The piece leading into a junction: if a change is needed it has to happen there,
                // and blocking it only gets it squeezed in later. JunctionChange finishes it in time.
                if (i + 1 < items.Length && items[i + 1].prefabPath != null)
                {
                    if (blocked.Remove(item)) item.allowedToLaneChange = true;
                    continue;
                }

                if (changed || room + gone < needed)
                {
                    if (item.allowedToLaneChange && !held.Contains(item))
                    {
                        item.allowedToLaneChange = false;
                        blocked.Add(item);
                    }
                }
                else if (blocked.Remove(item)) item.allowedToLaneChange = true;
            }
            if (blocked.Count > 200) blocked.Clear();
        }
        catch { } // the path can change under us
    }

    private void Unblock()
    {
        foreach (var item in blocked) item.allowedToLaneChange = true;
        blocked.Clear();
    }

    // Pathfinding squeezes a change into whatever road is left, down to none at all, and can
    // plan the junction beyond from your old lane. Both are a swerve, so the change goes.
    private bool CancelUnsafe(PlannedPathData planned, Unit truck, float speed, double now)
    {
        try
        {
            PlannedItem? item = planned.PlannedPath.FirstOrDefault();
            if (item == null || item.targetLaneIndex == 0 || item.prefabPath != null) return false;
            // 21 Dec 22:37:37: Pathfinding called the oncoming lane its lane 1 and moved into it at 54 km/h. Checked before
            // anything else, a junction ahead included.
            int into = Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction).Side;
            if (!Rig.PassingOpposite && (into < 0 && Rig.OncomingLeft || into > 0 && Rig.OncomingRight)
                && !(ChangeStart?.GetValue(item) is float from && !float.IsNaN(from)
                     && MathF.Abs(item.GetFactorFor(truck.Origin) - from) * item.GetLength() > 25f))
            {
                PlanRepair.StayInLane(item, true);
                changing = false;
                Release(false);
                if (now - cancelledAt > 5)
                {
                    Rig.Report($"Lane guard: cancelled a lane change {(into < 0 ? "left" : "right")}: oncoming traffic was in that lane a moment ago");
                    Say("Lane change cancelled", "That lane has oncoming traffic");
                }
                cancelledAt = now;
                return true;
            }
            // Leading into a junction that starts in the new lane, the change is wanted there:
            // cancelling only brings it back later and shorter. One into the old lane still goes.
            if (planned.PlannedPath.Count > 1 && planned.PlannedPath[1].prefabPath is not null
                && PathShift.Read(item, item.targetLaneIndex) is { } road
                && JunctionChange.StartsInTarget(road, planned.PlannedPath[1]) == true) return false;

            float at = item.GetFactorFor(truck.Origin), length = item.GetLength();
            float gone = ChangeStart?.GetValue(item) is float start && !float.IsNaN(start)
                ? MathF.Abs(at - start) * length : 0f;
            if (gone > 25f) return false; // too late: going back would swerve as well

            float room = ((int)item.direction == 1 ? at : 1f - at) * length;
            bool tooShort = room + gone < MathF.Max(MinRoom, speed * 3f);
            bool jumps = false;
            if (!tooShort && planned.PlannedPath.Count > 1)
            {
                var before = planned.InterpolateDist(length - 1f, affectLaneChange: false);
                var after = planned.InterpolateDist(length + 1f, affectLaneChange: false);
                jumps = before != null && after != null
                        && Vector3.Distance(before.Value.Position, after.Value.Position) > 3.5f;
            }
            if (!tooShort && !jumps) return false;

            item.targetLaneIndex = 0; // Pathfinding then cancels the indicator itself
            if (tooShort) PlanRepair.StayInLane(item);     // and the route goes on from this lane
            changing = false;          // cancelled is not made
            Release(false);
            if (now - cancelledAt > 5)
            {
                Rig.Report($"Lane guard: cancelled a lane change, {(tooShort ? $"only {room:F0} m of road left" : "the junction ahead starts in the old lane")}");
                Say("Lane change cancelled", "Too close to the junction");
            }
            cancelledAt = now;
            return true;
        }
        catch { return false; } // the path can change under us
    }

    private readonly JunctionChange junction = new();

    private void StopEasing() => junction.Stop(true);

    // Not once you are already moving across, or running out of road to do it on.
    private static bool CanWait(PlannedPathData planned, Unit truck)
    {
        try
        {
            PlannedItem? item = planned.PlannedPath.FirstOrDefault();
            if (item == null) return false;
            if (item.targetLaneIndex == 0) return true; // the change is further on
            float at = item.GetFactorFor(truck.Origin), length = item.GetLength();
            if (ChangeStart?.GetValue(item) is float start && !float.IsNaN(start)
                && MathF.Abs(at - start) * length > 30f) return false;
            return ((int)item.direction == 1 ? at : 1f - at) * length > LastChance;
        }
        catch { return false; }
    }

    private void Release(bool restore)
    {
        if (heldSince < 0) return;
        foreach (var item in held)
        {
            if (!restore) PlanRepair.StayInLane(item, true); // drop the change, Pathfinding cancels the indicator
            item.allowedToLaneChange = true;
        }
        Rig.Report(restore ? "Lane guard: lane clear, change let through" : "Lane guard: gave up, staying in lane");
        if (restore) Say("Lane change going", "The lane is clear");
        held.Clear();
        heldSince = -1;
        Rig.GuardHolding = false;
    }

    private static void Say(string title, string content) => NotificationHandler.Current.SendNotification(new Notification
    {
        Id = "BlindSpotBeeper.Guard",
        Title = title,
        Content = content,
        CloseAfter = 3,
    });
}
