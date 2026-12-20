using System.Numerics;

using ETS2LA.Game.Data;
using ETS2LA.Game.SDK;
using PathLib;
using TruckLib.Models.Ppd;

namespace BlindSpotBeeper;

/// <summary>A lane change or lane join coming up, found before any indicator comes on.</summary>
/// <param name="Distance">Metres from the truck to where it happens.</param>
/// <param name="Side">Which side the other lane is on: -1 left, +1 right.</param>
/// <param name="Cars">Vehicles in that lane, as if it already ran beside you.</param>
internal sealed record Merge(float Distance, int Side, List<LaneCar> Cars);

internal static class MergeAhead
{
    private const float Reach = 160f;
    private const float Step = 4f;

    private readonly record struct Point(float Distance, Vector3 Position);

    public static Merge? Find(PlannedPathData planned, Unit truck)
    {
        var route = new List<Point>();
        float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength;
        for (float s = -20f; s <= Reach + 60f; s += Step)
        {
            if (Sample(planned, here + s) is Vector3 p) route.Add(new Point(s, p));
        }
        if (route.Count < 4) return null;
        return Join(planned, route) ?? LaneChange(planned, truck, here);
    }

    // Two lanes of a junction file running into one, where yours is the one that gives way.
    private static Merge? Join(PlannedPathData planned, List<Point> route)
    {
        foreach (var item in planned.PlannedPath.ToArray())
        {
            PrefabPath? mine = item.prefabPath;
            PrefabDescriptor? file = mine?.Prefab.Descriptor;
            if (mine == null || file == null || Loops(file)) continue; // roundabouts are not on-ramps
            var toWorld = PrefabGeometry.WorldTransform(mine.Prefab);
            if (toWorld == null) continue;

            for (int k = 1; k < mine.Curves.Count; k++)
            {
                NavCurve joined = mine.Curves[k], own = mine.Curves[k - 1];
                if (joined.PreviousLines.Count < 2) continue;

                Vector3 point = toWorld(joined.StartPosition);
                var nearest = route.MinBy(r => Flat(r.Position, point));
                if (Flat(nearest.Position, point) > 5f || nearest.Distance is < -8f or > Reach) continue;

                Vector2 onward = Direction(toWorld(joined.StartPosition), toWorld(joined.EndPosition));
                float myBend = Angle(Direction(toWorld(own.StartPosition), toWorld(own.EndPosition)), onward);

                foreach (int index in joined.PreviousLines)
                {
                    NavCurve other = file.NavCurves[index];
                    if (Vector3.Distance(other.StartPosition, own.StartPosition) < 0.5f) continue; // that is yours

                    var branch = Branch(file, other, toWorld);
                    float theirBend = Angle(Direction(branch[^2], point), onward);
                    // Junction turns also share an exit, but arrive at an angle.
                    if (theirBend > 0.4f || myBend > 0.7f) continue;

                    int ours = (byte)own.PriorityModifier, theirs = (byte)other.PriorityModifier;
                    if (!(ours < theirs || ours == theirs && myBend > theirBend + 0.02f)) continue;

                    Vector2 to = new(branch[^3].X - point.X, branch[^3].Z - point.Z);
                    int side = Vector2.Dot(to, new Vector2(-onward.Y, onward.X)) > 0 ? 1 : -1;
                    return new Merge(nearest.Distance, side, CarsOn(branch, route, nearest.Distance));
                }
            }
        }
        return null;
    }

    // Some lane of the junction leads back into itself.
    private static bool Loops(PrefabDescriptor file)
    {
        for (int i = 0; i < file.NavCurves.Count; i++)
        {
            var seen = new HashSet<int>();
            var next = new Stack<int>(file.NavCurves[i].NextLines);
            while (next.Count > 0)
            {
                int n = next.Pop();
                if (n == i) return true;
                if (!seen.Add(n)) continue;
                foreach (int m in file.NavCurves[n].NextLines) next.Push(m);
            }
        }
        return false;
    }

    // The other lane from far back up to the join: its curves, then straight on backwards.
    private static List<Vector3> Branch(PrefabDescriptor file, NavCurve last, Func<Vector3, Vector3> toWorld)
    {
        var points = PrefabGeometry.Sample(last, toWorld).ToList();
        NavCurve first = last;
        for (int i = 0; i < 4 && first.PreviousLines.Count > 0; i++)
        {
            first = file.NavCurves[first.PreviousLines[0]];
            points.InsertRange(0, PrefabGeometry.Sample(first, toWorld));
        }
        Vector3 start = points[0], along = Vector3.Normalize(points[1] - points[0]);
        for (float back = Step; back <= 160f; back += Step) points.Insert(0, start - along * back);
        return points;
    }

    private static List<LaneCar> CarsOn(List<Vector3> branch, List<Point> route, float join)
    {
        // Distance of every branch point to the join, which is its last point.
        var toJoin = new float[branch.Count];
        for (int i = branch.Count - 2; i >= 0; i--) toJoin[i] = toJoin[i + 1] + Flat(branch[i], branch[i + 1]);

        var cars = new List<LaneCar>();
        foreach (var (position, length, speed) in Moving())
        {
            float best = 4f, remaining = float.NaN;
            for (int i = 0; i < branch.Count; i++)
            {
                float d = Flat(position, branch[i]);
                if (d < best && MathF.Abs(position.Y - branch[i].Y) < 3f) (best, remaining) = (d, toJoin[i]);
            }
            // Or already past the join, on your route.
            foreach (var r in route)
            {
                float d = Flat(position, r.Position);
                if (r.Distance > join && d < best && MathF.Abs(position.Y - r.Position.Y) < 3f)
                    (best, remaining) = (d, join - r.Distance);
            }
            if (!float.IsNaN(remaining)) cars.Add(new LaneCar(join - remaining, length, speed));
        }
        return cars;
    }

    // A lane change Pathfinding already has in its plan but has not signalled yet. Read off
    // the plan itself: asking PathLib to sample it "with the change" would carry it out.
    private static Merge? LaneChange(PlannedPathData planned, Unit truck, float here)
    {
        var items = planned.PlannedPath.ToArray();
        float start = 0f;
        for (int i = 0; i < items.Length; i++, start += items[i - 1].GetLength())
        {
            var item = items[i];
            float distance = start - here;
            // The piece you are on is Pathfinding's own business. Target 0 means no change.
            if (i == 0 || item.targetLaneIndex == 0 || item.targetLaneIndex == item.laneIndex) continue;
            if (distance is < 10f or > Reach) continue;

            int turn = (item.laneIndex - item.targetLaneIndex) * ((int)item.direction == 1 ? -1 : 1);
            int side = turn > 0 ? 1 : -1;
            var cars = new List<LaneCar>();
            foreach (var (position, length, speed) in Moving(truck))
            {
                var (along, across) = truck.ToLocal(position);
                if (across * side is >= 2f and <= 8f && MathF.Abs(along) < 150f)
                    cars.Add(new LaneCar(along, length, speed));
            }
            return new Merge(distance, side, cars);
        }
        return null;
    }

    private static IEnumerable<(Vector3 Position, float Length, float Speed)> Moving(Unit? yourWay = null)
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) yield break;
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero || vehicle.speed < 3f) continue;
            if (yourWay is { } truck && Rig.Oncoming(vehicle.id, truck)) continue;
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
                if (part.Position != Vector3.Zero) yield return (part.Position, part.Size.Z, vehicle.speed);
        }
    }

    private static Vector3? Sample(PlannedPathData planned, float at)
    {
        if (at < 0 || at > planned.TotalLength) return null;
        try { return planned.InterpolateDist(at, affectLaneChange: false)?.Position; }
        catch { return null; } // the path can end mid-item
    }

    private static float Flat(Vector3 a, Vector3 b) => Vector2.Distance(new(a.X, a.Z), new(b.X, b.Z));
    private static Vector2 Direction(Vector3 from, Vector3 to) => Vector2.Normalize(new(to.X - from.X, to.Z - from.Z));
    private static float Angle(Vector2 a, Vector2 b) => MathF.Acos(Math.Clamp(Vector2.Dot(a, b), -1f, 1f));
}
