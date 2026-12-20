using System.Numerics;

using ETS2LA.Backend.Events;
using ETS2LA.Game.Data;
using ETS2LA.Game.SDK;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Decides whether an indication is worth a blind spot warning. It is not when there is
///  no lane on that side, or when you are signalling a corner. A corner stays a corner
///  until the indicator goes off.
/// </summary>
internal class TurnWatch
{
    private static volatile PlannedPathData? path;

    static TurnWatch() => Events.Current.Subscribe<PlannedPathData>("Pathfinding.PlannedPathData", data => path = data);

    /// <summary>The route Pathfinding last planned, if it is usable.</summary>
    public static PlannedPathData? Path => path is { HasError: false } p ? p : null;

    private int latched;

    /// <returns>True if the blind spot should stay quiet for this indication.</returns>
    public bool Update(Unit truck, int side)
    {
        if (side == 0) { latched = 0; return false; }
        PlannedPathData? planned = Path;

        // A ramp joining the road bends like a corner, and its junction can carry a turn signal,
        // but a lane joining on the side you indicate is a merge.
        try
        {
            if (planned != null && MergeAhead.Find(planned, truck) is { } join && join.Side == side)
            {
                latched = 0;
                return false;
            }
        }
        catch { } // the path can change under us

        if (side == Rig.TurnSignal || Rig.PassingOpposite) latched = side; // known to be for a turn, however far off
        if (planned == null) return false;

        bool? lane = LaneBeside(planned, truck, side);
        // With a lane right there, only a corner close by means you are not changing lanes.
        if (latched != side && Turning(planned, truck.Origin, side, lane == true ? 40f : 110f)) latched = side;
        return latched == side || lane == false;
    }

    // True or false on an ordinary road, null where the map cannot tell (junctions, ramps).
    internal static bool? LaneBeside(PlannedPathData planned, Unit truck, int side)
    {
        try
        {
            float factor = planned.GetFactorForPoint(truck.Origin);
            PlannedItem? item = planned.GetItemForFactor(factor);
            if (item?.item is not (ParsedRoad or ParsedRoadList)) return null;
            float t = planned.FactorToItemFactor(factor, item);

            // Which half of the road each nearby lane is on, and how far across from you.
            var lanes = new List<(Side Half, float Across)>();
            foreach (Side half in new[] { Side.Left, Side.Right })
            {
                int count = item.item is ParsedRoad one ? one.GetLaneCount(half) : ((ParsedRoadList)item.item).GetLaneCount(half);
                for (int i = 0; i < count; i++)
                {
                    Vector3 point = item.item is ParsedRoad road
                        ? road.InterpolateBetweenLanes(t, half, i).Position
                        : ((ParsedRoadList)item.item).InterpolateBetweenLanes(t, half, i).Position;
                    var (along, across) = truck.ToLocal(point);
                    if (MathF.Abs(along) > 20f) continue;
                    lanes.Add((half, across));
                }
            }
            // Only trust "no lane" if we could see the one you are driving in.
            var own = lanes.Where(l => MathF.Abs(l.Across) < 3f).OrderBy(l => MathF.Abs(l.Across)).ToList();
            if (own.Count == 0) return null;
            // The other half of the road is the other direction, not a lane to move into.
            if (lanes.Any(l => l.Half == own[0].Half && l.Across * side is > 2f and < 7.5f)) return true;
            return TrafficBeside(truck, side) ? true : false;
        }
        catch { return null; }
    }

    // A vehicle driving alongside shows there is a lane, whatever the map says.
    private static bool TrafficBeside(Unit truck, int side)
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return false;

        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        return traffic.vehicles.Any(v =>
        {
            if (v.Position == Vector3.Zero || v.speed < 5f || Rig.Oncoming(v.id, truck)) return false;
            var (along, across) = truck.ToLocal(v.Position);
            if (across * side is < 2f or > 7.5f || MathF.Abs(along) > 40f) return false;
            var corners = v.GetCornersOnGround();
            return MathF.Abs(Vector3.Dot(Vector3.Normalize(corners[3] - corners[0]), forward)) > 0.85f;
        });
    }

    internal static bool Turning(PlannedPathData planned, Vector3 truck, int side, float reach)
    {
        var points = new List<Vector3>();
        float here = planned.GetFactorForPoint(truck) * planned.TotalLength;
        for (float s = -16f; s <= reach; s += Geometry.RouteStep)
        {
            float at = here + s;
            if (at < 0 || at > planned.TotalLength) continue;
            try
            {
                var point = planned.InterpolateDist(at, affectLaneChange: false);
                if (point != null) points.Add(point.Value.Position);
            }
            catch { } // the path can end mid-item
        }
        return Geometry.IsTurning(points, side);
    }
}
