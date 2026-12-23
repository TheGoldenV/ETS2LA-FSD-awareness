using System.Numerics;
using System.Reflection;

using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Pathfinding spreads every lane change over five times the speed limit in metres, at least
///  100 m, whatever road is left. Planned on a short piece leading into a junction it is only
///  half done where the junction starts in the new lane, the truck is metres off the path, and
///  Pathfinding drops the route. This takes such a change over and finishes it on the road that
///  is left, by moving the path across (a copy of the road, as Two-Way Overtake does), slowing
///  you down if it would otherwise move you sideways too fast.
/// </summary>
internal sealed class JunctionChange
{
    private const float MostSideways = 1.5f; // m/s across before it slows you down

    private readonly ControlChannelDefinition pedal = new() { Id = "BlindSpotBeeper.JunctionChange", Timeout = 0.5f };
    private PathShift? shift;
    private bool braking;
    private PlannedItem? refused;

    public bool Active => shift != null;

    public void Stop(bool restore)
    {
        if (restore) shift?.Restore();
        shift = null;
        if (braking) Pedal.Release(pedal);
        braking = false;
    }

    public void Step(PlannedPathData planned, List<Unit> rig, float speed, GameTelemetryData data, FieldInfo? changeStart)
    {
        Unit truck = rig[0];
        try
        {
            var items = planned.PlannedPath.ToArray();
            if (shift != null)
            {
                // Onto the junction, so the piece has left the route, or the route was rebuilt: done.
                if (items.Length == 0 || !ReferenceEquals(items[0], shift.Item)) { Stop(false); return; }
                Drive(shift, truck, speed, data, null);
                return;
            }
            if (items.Length < 2 || items[0].prefabPath != null || items[1].prefabPath == null || items[0].targetLaneIndex == 0) return;

            PlannedItem item = items[0];
            float at = item.GetFactorFor(truck.Origin), length = item.GetLength();
            float room = ((int)item.direction == 1 ? at : 1f - at) * length;
            float gone = changeStart?.GetValue(item) is float start && !float.IsNaN(start) ? MathF.Abs(at - start) * length : 0f;
            float stretch = 5f * MathF.Max(20f, data.truckFloat.speedLimit);
            if (room + gone >= stretch + 5f) return; // it finishes in time on its own

            var (side, lanes) = Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction);
            if (lanes != 1) return; // two or more at once is not something to squeeze in
            // Something in the way: leave it to Pathfinding and Lane Change Guard.
            if (Rig.Occupied(rig, speed, side)) return;

            var fresh = PathShift.Read(item, item.targetLaneIndex);
            if (fresh == null || StartsInTarget(fresh, items[1]) != true) return;
            float a = fresh.Along(truck.Origin);
            float now = Math.Clamp(fresh.Fraction(truck.Origin, a) ?? 0f, 0f, 1f);
            // 21 Dec 22:58:13: 36 m left at 99 km/h. It braked at 0.6 to fit the change in, from 99 to 44, and so did
            // six more on 20 Dec at 120 to 166 km/h. Too late is too late: stay in the lane, the green line goes on from there.
            if (ChangeMath.TooLate(room, speed, (1f - now) * fresh.Width))
            {
                PlanRepair.StayInLane(item);
                if (!ReferenceEquals(refused, item))
                    Rig.Report($"Junction change: too late, {room:F0} m left at {speed * 3.6f:F0} km/h: staying in this lane");
                refused = item;
                return;
            }
            item.targetLaneIndex = 0; // ours from here: one move, no half-done change left under it
            shift = fresh;
            Rig.Report($"Junction change: Pathfinding's lane change needs {stretch:F0} m, {room:F0} m left before the junction; " +
                       $"finishing it on the path, {now:P0} across");
            Drive(shift, truck, speed, data, now);
        }
        catch { Stop(true); } // the path can change under us
    }

    /// <summary>
    ///  Whether the junction after the item starts in the lane the change goes to (true), in the
    ///  lane you are in (false), or neither can be told (null). Measured, not taken on trust.
    /// </summary>
    public static bool? StartsInTarget(PathShift road, PlannedItem next)
    {
        var (home, there) = road.FarEnd();
        Vector3? a = next.Interpolate(0.01f, 0f, false)?.Position, b = next.Interpolate(0.99f, 0f, false)?.Position;
        if (a == null || b == null) return null;
        Vector3 entry = Flat(a.Value, home) < Flat(b.Value, home) ? a.Value : b.Value;
        float toThere = Flat(entry, there), toHome = Flat(entry, home);
        if (toThere < 2.5f && toThere < toHome) return true;
        if (toHome < 2.5f && toHome < toThere) return false;
        return null;
    }

    private static float Flat(Vector3 a, Vector3 b) => new Vector2(a.X - b.X, a.Z - b.Z).Length();

    private void Drive(PathShift road, Unit truck, float speed, GameTelemetryData data, float? now)
    {
        float a = road.Along(truck.Origin);
        float room = MathF.Max(road.Length - a - 4f, 2f);
        float here = now ?? road.At(a);
        float left = MathF.Max(1f - here, 0f);
        // Steep enough to be across before the end, otherwise a normal lane change's pace.
        float most = MathF.Max(TwoWayMath.Sideways / MathF.Max(speed, 5f) / road.Width, 1.1f * left / room);
        road.Step(a, 1f, MathF.Max(room - 2f, 2f), most, now);

        // Faster than that would swing you across too hard: slow down so it fits.
        float fits = left < 0.03f ? float.MaxValue : MathF.Max(MostSideways * room / (left * road.Width), 3f);
        if (speed > fits + 0.5f)
        {
            Pedal.Brake(pedal, Math.Clamp(0.05f + (speed - fits) * 0.03f, 0.05f, 0.25f), data);
            braking = true;
        }
        else if (braking)
        {
            Pedal.Release(pedal);
            braking = false;
        }
    }
}
