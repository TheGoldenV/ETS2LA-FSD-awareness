using System.Collections;
using System.Diagnostics;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;

using ETS2LA.Backend;
using ETS2LA.Game.Data;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.State;
using Autonomy;
using PathLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace BlindSpotBeeper;

/// <summary>
///  Mends Pathfinding's plan where it breaks: a lane change that came too late, a jump sideways between two junctions, a lane
///  for cars only, and a plan that cannot start because you are in a junction.
///
///  Runs inside Pathfinding's own message, which is the last thing it does each tick: nothing else is at its list then. If a
///  member it needs is missing, or anything goes wrong, it stays off until ETS2LA is started again.
/// </summary>
public static class PlanRepair
{
    /// <summary>All of it.</summary>
    public static volatile bool On = true;

    /// <summary>Starting the plan again inside a junction.</summary>
    public static volatile bool Restart = false;

    /// <summary>
    ///  Cuts a change over several lanes down to the first one; the exit coach asks for the next. Off: Lane Change Guard cancels
    ///  a change that ends in another lane than the junction starts in, so it needs to know of this first.
    /// </summary>
    public static volatile bool OneAtATime = false;

    private const float Seam = 2f;          // m sideways between two pieces that gets written down
    private const BindingFlags Any = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance;

    private static volatile PlannedItem? stay, later;
    private static bool broken;

    /// <summary>It has found Pathfinding and is mending its plans. Without that a lane change asked for twice jumps sideways.</summary>
    public static bool Works => On && !broken && plugin != null;
    private static object? plugin;
    private static FieldInfo? plan, nodes, navigation;
    private static readonly FieldInfo? changeStart = typeof(PlannedItem).GetField("laneChangeStartFactor", Any);
    private static readonly Stopwatch clock = Stopwatch.StartNew();
    private static double triedAt = -100;
    private static readonly HashSet<(ulong, ulong)> told = new();
    private static readonly Dictionary<(ulong, ulong), (int Times, double At)> mended = new();
    private static readonly Dictionary<ulong, ulong> exits = new();                     // how the plan left each junction, last time
    private static readonly Dictionary<ulong, List<Through>> ways = new();

    private sealed record Through(PrefabPath Path, Node In, Node Out, WayThrough Way);

    // Where the truck is, null with the assists off. A field, so that it can be tried without the game.
    private static Func<(Vector3 At, float Heading, float Speed)?> truckNow = () =>
        !ApplicationState.Current.EnableAssists || GameTelemetry.Current.GetCurrentData() is not { } d ? null
        : (d.truckPlacement.coordinate.ToVector3(), (float)d.truckPlacement.rotation.X, MathF.Abs(d.truckFloat.speed));

    /// <summary>
    ///  The change planned on this piece comes too late. Drops it and lets the route go on from the lane you are in, instead of
    ///  sideways where the junction starts. From any thread.
    /// </summary>
    /// <param name="onlyWhenTooLate">
    ///  For a change given up with road left: somebody may ask for it again. The route is left alone until there is no room for
    ///  that any more, and for good if the change is asked for again before.
    /// </param>
    public static void StayInLane(PlannedItem item, bool onlyWhenTooLate = false)
    {
        item.targetLaneIndex = 0;
        if (onlyWhenTooLate) later = item;
        else stay = item;
    }

    /// <summary>Call from the handler of Pathfinding's message, on its own thread.</summary>
    public static void Step(PlannedPathData data)
    {
        if (broken || !On) return;
        try { Work(data); }
        catch (Exception e) { Off(e.Message); }
    }

    private static void Off(string why)
    {
        broken = true;
        Rig.Report($"Plan repair: off until ETS2LA is started again: {why}");
    }

    // Its own method: a type or member that is gone shows up as an exception on the way in here, not in Step.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Work(PlannedPathData data)
    {
        if (!Ready(out string? missing)) { if (missing != null) Off(missing); return; }
        if (plan!.GetValue(plugin) is not List<PlannedItem> items) return;
        if (data.HasError)
        {
            if (items.Count == 0 && data.ErrorMessage?.StartsWith("No suitable starting road") == true && !BackOnRealWay(items) && Restart) TryRestart(items);
            return;
        }
        if (items.Count == 0) return;

        Forget(items);
        bool changed = Late(items);
        changed |= NotForTrucks(items);
        changed |= Jumps(items);
        Onto(items);
        if (OneAtATime) FirstLane(items);
        if (!changed) changed = TakeRealWay(items);
        // A new list: others may be reading the one in the message.
        if (changed) data.PlannedPath = items.ToList();

        if (exits.Count > 500) exits.Clear();
        foreach (var i in items)
            if (i.item is ParsedPrefab p && i.endNode != null) exits[p.Prefab.Uid] = i.endNode.Uid;
        Look(items);
    }

    private static bool Ready(out string? missing)
    {
        missing = null;
        if (plugin != null) return true;
        var found = PluginBackend.Current.PluginHandler?.LoadedPlugins.ToArray().FirstOrDefault(p => p.GetType().Name == "PathfindingPlugin");
        if (found == null) return false;    // not loaded yet
        Type type = found.GetType();
        (plan, nodes, navigation) = (type.GetField("plannedPath", Any), type.GetField("nearbyNodes", Any), type.GetField("navigationData", Any));
        missing = Missing(type);
        if (missing != null) return false;
        plugin = found;
        return true;
    }

    /// <summary>What Pathfinding and its library no longer have of all this uses, null if it is all there.</summary>
    public static string? Missing(Type pathfinding)
    {
        string? Field(Type on, string name, Type? type = null) =>
            on.GetField(name, Any) is { } f && (type == null || type.IsAssignableFrom(f.FieldType)) ? null : $"{on.Name}.{name}";
        string? Method(Type on, string name, params Type[] takes) => on.GetMethod(name, Any, takes) != null ? null : $"{on.Name}.{name}()";
        var gone = new[]
        {
            Field(pathfinding, "plannedPath", typeof(List<PlannedItem>)), Field(pathfinding, "nearbyNodes", typeof(IEnumerable)), Field(pathfinding, "navigationData", typeof(NavigationData)),
            Field(typeof(PlannedPathData), "PlannedPath", typeof(List<PlannedItem>)), Field(typeof(PlannedPathData), "HasError"), Field(typeof(PlannedPathData), "ErrorMessage"),
            Field(typeof(PlannedItem), "item"), Field(typeof(PlannedItem), "prefabPath", typeof(PrefabPath)), Field(typeof(PlannedItem), "otherPrefabPaths", typeof(PrefabPath[])),
            Field(typeof(PlannedItem), "startNode", typeof(Node)), Field(typeof(PlannedItem), "endNode", typeof(Node)), Field(typeof(PlannedItem), "lastItem"),
            Field(typeof(PlannedItem), "laneIndex", typeof(int)), Field(typeof(PlannedItem), "targetLaneIndex", typeof(int)), Field(typeof(PlannedItem), "direction"),
            Field(typeof(PlannedItem), "laneChangeStartFactor", typeof(float)), Method(typeof(PlannedItem), "GetFactorFor", typeof(Vector3)),
            Method(typeof(PlannedItem), "GetLane"), Method(typeof(PlannedItem), "GetLane", typeof(int)), Method(typeof(ParsedRoadList), "InterpolateLane", typeof(float), typeof(Side), typeof(int), typeof(float)), Method(typeof(PlannedItem), "GetLength"),
            Method(typeof(ParsedPrefab), "GetPathsFromNodeToNode", typeof(Node), typeof(Node), typeof(Vector3)), Method(typeof(PrefabPath), "Interpolate", typeof(float), typeof(float)),
            Method(typeof(PrefabPath), "GetFactorForPoint", typeof(Vector3)), Method(typeof(ParsedRoadList), "GetBestLaneFor", typeof(Vector3), typeof(bool), typeof(bool)),
        }.Where(m => m != null).ToList();
        return gone.Count == 0 ? null : $"this version has no {string.Join(", ", gone)}";
    }

    // Where a change began stays written down when somebody cancels it by taking its target away. Asked for again on the same
    // road it would go on from there: halfway across at once.
    private static void Forget(List<PlannedItem> items)
    {
        foreach (var i in items)
            if (i.targetLaneIndex == 0 && changeStart!.GetValue(i) is float f && !float.IsNaN(f)) changeStart.SetValue(i, float.NaN);
    }

    // The change was given up: go on from the lane you are in.
    private static bool Late(List<PlannedItem> items)
    {
        if (later is { } waiting)
        {
            int i = items.IndexOf(waiting);
            if (i < 0 || waiting.targetLaneIndex != 0) later = null;
            else if (truckNow() is var (truck, _, speed) && ChangeMath.TooLate(Room(items, i, truck), speed, Geometry.LaneMetres)) (stay, later) = (waiting, null);
        }
        if (stay is not { } item) return false;
        stay = null;
        int at = items.IndexOf(item);
        if (at < 0 || at + 1 >= items.Count || item.item is not ParsedRoadList || items[at + 1] is RealWayItem) return false;
        item.targetLaneIndex = 0;
        PlannedItem next = items[at + 1];
        if (next.item is not ParsedPrefab prefab || next.prefabPath == null || Exit(item) is not { } end) return false;
        if (SeamMath.Flat(Entry(next.prefabPath, next.startNode), end) <= Seam) return false;     // it starts here already

        if (next.otherPrefabPaths.Length > 0)
        {
            var same = next.otherPrefabPaths.Select(p => Of(p, next.startNode)).ToList();
            int i = SeamMath.Pick(same, end, Seam);
            if (i >= 0)
            {
                Take(items, at + 1, next.otherPrefabPaths[i], end);
                Rig.Report("Plan repair: lane change too late, the route goes on from this lane");
                return true;
            }
        }
        // This lane does not go there: the straightest way it does go. The game's GPS finds a new route from there.
        var others = All(prefab).Where(t => t.In.Uid == next.startNode.Uid && t.Out.Uid != next.endNode.Uid).ToList();
        int other = SeamMath.Pick(others.Select(t => t.Way).ToList(), end, Seam);
        if (other < 0) return false;
        items[at + 1] = Make(prefab, others[other], others.Where(t => t.Out.Uid == others[other].Out.Uid && SeamMath.Flat(t.Way.Start, end) <= Seam), item);
        items.RemoveRange(at + 2, items.Count - at - 2);
        Rig.Report("Plan repair: lane change too late and this lane does not go that way: following the lane, the GPS will find a new route");
        return true;
    }

    // Metres from the truck to the end of this piece of the plan.
    private static float Room(List<PlannedItem> items, int last, Vector3 truck)
    {
        float f = items[0].GetFactorFor(truck);
        float room = ((int)items[0].direction == 1 && items[0].prefabPath == null ? f : 1f - f) * items[0].GetLength();
        for (int i = 1; i <= last; i++) room += items[i].GetLength();
        return room;
    }

    // A way through a junction that is for cars only, where trucks have one too: toll booths, mostly.
    private static bool NotForTrucks(List<PlannedItem> items)
    {
        if (truckNow() is not var (truck, _, speed)) return false;
        float far = 0f;
        for (int i = 0; i < items.Count; i++)
        {
            PlannedItem item = items[i];
            if (i == 0) { far = Room(items, 0, truck); continue; }      // in it already
            if (item.prefabPath is { } path && item.otherPrefabPaths.Length > 1 && Small(path))
            {
                var all = item.otherPrefabPaths.Select(p => Of(p, item.startNode)).ToList();
                int instead = SeamMath.InsteadOfCars(all, Array.IndexOf(item.otherPrefabPaths, path), far, speed);
                if (instead >= 0 && Reaches(items[i - 1], all[instead].Start))
                {
                    var before = items[i - 1];
                    int lane = before.item is ParsedRoadList road ? road.GetBestLaneFor(all[instead].Start, false, true) : 0;
                    int target = lane == before.laneIndex ? 0 : lane;
                    // Not with another change under way on the road you are on: a new target would move the truck sideways at once.
                    if (i == 1 && before.targetLaneIndex != 0 && target != before.targetLaneIndex) return false;
                    PrefabPath take = item.otherPrefabPaths[instead];
                    float aside = SeamMath.Flat(all[instead].Start, Entry(path, item.startNode));
                    // Leave Pathfinding only the ones for trucks that start there, or it takes the other back, or one that starts
                    // 3 m beside your lane.
                    item.otherPrefabPaths = item.otherPrefabPaths.Where((_, k) => !all[k].CarsOnly && SeamMath.Flat(all[k].Start, all[instead].Start) <= 1.5f).ToArray();
                    item.prefabPath = take;
                    if (before.item is ParsedRoadList && before.targetLaneIndex != target)
                    {
                        before.targetLaneIndex = target;
                        changeStart!.SetValue(before, float.NaN);
                    }
                    items.RemoveRange(i + 1, items.Count - i - 1);
                    Rig.Report($"Plan repair: the route went through a lane for cars only, {far:F0} m ahead. Took the one for trucks{(aside > 1f ? $", {aside:F0} m beside it" : "")}");
                    return true;
                }
            }
            far += item.GetLength();
        }
        return false;
    }

    // On a road you can change over to it; from a junction it has to start where that one ends.
    private static bool Reaches(PlannedItem before, Vector3 start) =>
        before.item is ParsedRoadList || Exit(before) is { } end && SeamMath.Flat(end, start) <= 1.5f;

    // Two junctions in a row with the second starting about a lane beside the end of the first.
    private static bool Jumps(List<PlannedItem> items)
    {
        for (int i = 1; i < items.Count; i++)
        {
            var (a, b) = (items[i - 1], items[i]);
            if (a.prefabPath == null || b.prefabPath == null || a is RealWayItem || b is RealWayItem || Exit(a) is not { } end) continue;
            Vector3 start = Entry(b.prefabPath, b.startNode);
            float gap = SeamMath.Flat(end, start);
            if (gap is < 2.5f or > 7f) continue;
            var key = Key(a, b);
            double now = clock.Elapsed.TotalSeconds;
            if (mended.TryGetValue(key, out var before) && now - before.At < 120 && before.Times >= 2) continue;      // Pathfinding puts it back

            // Another way through the second one that starts where the first ends.
            Vector3? onto = i + 1 < items.Count && items[i + 1].prefabPath == null ? OnRoad(items[i + 1], false, 0.3f) : null;
            int other = SeamMath.Pick(b.otherPrefabPaths.Select(p => Of(p, b.startNode)).ToList(), end, 1.5f, onto);
            if (other >= 0) Take(items, i, b.otherPrefabPaths[other], end);
            else if (i > 1)
            {
                // Or one through the first that ends where the second starts, from the same lane.
                Vector3 from = Entry(a.prefabPath, a.startNode);
                var ways = a.otherPrefabPaths.Select(p => Of(p, a.startNode)).ToList();
                int first = Enumerable.Range(0, ways.Count).Where(k => SeamMath.Flat(ways[k].Start, from) <= 1.5f && SeamMath.Flat(ways[k].End, start) <= 1.5f && (!ways[k].CarsOnly || Small(a.prefabPath)))
                    .DefaultIfEmpty(-1).First();
                if (first < 0) continue;
                a.prefabPath = a.otherPrefabPaths[first];
            }
            else continue;
            if (mended.Count > 500) mended.Clear();
            mended[key] = (now - before.At < 120 ? before.Times + 1 : 1, now);
            Rig.Report($"Plan repair: the route jumped {gap:F1} m sideways between two junctions at {end.X:F0}, {end.Z:F0}: took the way that joins up");
            return true;
        }
        return false;
    }

    // A road entered in another lane than the junction before it ends in: Pathfinding swapped the way through the junction after
    // it had added the road. Start in the lane it really ends in and change over on the road, instead of 4.5 m sideways at once.
    private static void Onto(List<PlannedItem> items)
    {
        for (int i = 1; i < items.Count; i++)
        {
            var (a, b) = (items[i - 1], items[i]);
            if (a.prefabPath == null || b.item is not ParsedRoadList road || b.laneIndex == 0 || Exit(a) is not { } end) continue;
            float Gap() => OnRoad(b, false, 0.3f) is { } s && OnRoad(b, false, 5f) is { } on ? MathF.Abs(SeamMath.Aside(s, on, end)) : 0f;
            if (Gap() is < 2.5f or > 12f) continue;
            int was = b.laneIndex, lane = road.GetBestLaneFor(end, false, true);
            if (lane * was <= 0 || lane == was) continue;       // the other half of the road is no lane to start in
            b.laneIndex = lane;
            if (Gap() > 1.5f) { b.laneIndex = was; continue; }
            // To the lane the next junction starts in, which need not be the one Pathfinding was changing to.
            int to = b.targetLaneIndex != 0 ? b.targetLaneIndex : i + 1 < items.Count ? was : 0;
            if (i + 1 < items.Count && items[i + 1] is { prefabPath: { } next } after) to = road.GetBestLaneFor(Entry(next, after.startNode), false, true);
            b.targetLaneIndex = to == lane || to * lane <= 0 ? 0 : to;
            changeStart!.SetValue(b, float.NaN);
            if (told.Add(Key(a, b))) Rig.Report($"Plan repair: the route left a junction in lane {lane} but went on in lane {was} at {end.X:F0}, {end.Z:F0}: changing over on the road instead");
        }
    }

    private static void FirstLane(List<PlannedItem> items)
    {
        PlannedItem item = items[0];
        if (item.prefabPath != null || item.targetLaneIndex == 0 || item.targetLaneIndex * item.laneIndex <= 0) return;
        int over = item.targetLaneIndex - item.laneIndex;
        if (Math.Abs(over) > 1) item.targetLaneIndex = item.laneIndex + Math.Sign(over);
    }

    // Written down once each: whether, and where, the plan does not join up.
    private static void Look(List<PlannedItem> items)
    {
        if (told.Count > 2000) told.Clear();
        for (int i = 1; i < items.Count; i++)
        {
            var (a, b) = (items[i - 1], items[i]);
            var key = Key(a, b);
            if (told.Contains(key)) continue;
            Vector3? end = a.targetLaneIndex != 0 && a.item is ParsedRoadList road && a.GetLane(a.targetLaneIndex) is { } to
                ? road.InterpolateLane((int)a.direction == 1 ? 0f : 1f, to.Item1, to.Item2, 0f).Position : Exit(a);
            Vector3? start = b.prefabPath != null ? Entry(b.prefabPath, b.startNode) : OnRoad(b, false, 0.3f);
            if (end is not { } e || start is not { } s) continue;
            // Only what is sideways counts: some junction curves start a few metres in.
            Vector3? back = a.prefabPath != null ? a.prefabPath.Interpolate(0.9f, 0f)?.Position : OnRoad(a, true, 5f);
            if (back is not { } c) continue;
            float side = SeamMath.Aside(c, e, s);
            if (MathF.Abs(side) <= Seam) continue;
            told.Add(key);
            static string Name(PlannedItem i) => i.prefabPath != null ? "junction" : $"road (lane {i.laneIndex}{(i.targetLaneIndex != 0 ? $" to {i.targetLaneIndex}" : "")})";
            Rig.Report($"Plan seam: {Name(a)} to {Name(b)}, {MathF.Abs(side):F1} m to the {(side < 0f ? "left" : "right")} at {e.X:F0}, {e.Z:F0} ({key.Item1:X} to {key.Item2:X})");
        }
    }

    // ---- the lanes that real traffic takes ----

    /// <summary>Where roads that are only drawn for the map run through something solid, follow the lane the game's traffic takes.</summary>
    public static volatile bool RealWays = true;
    private static double lookedAt = -100;
    private static object? lookedIn;
    private static (PlannedItem? First, PlannedItem? Last, int Count) lookedFor;
    private static RealWayItem? real;

    private static bool TakeRealWay(List<PlannedItem> items)
    {
        if (!RealWays || Scenery.Latest is not { Ways.Length: > 0 } scene || items.Count < 2 || truckNow() is not var (truck, _, speed) || speed > 20f) return false;
        // Again only when something is new: this runs with every plan.
        double now = clock.Elapsed.TotalSeconds;
        var what = (items[0], items[^1], items.Count);
        if (ReferenceEquals(lookedIn, scene) && lookedFor == what && now - lookedAt < 1 || now - lookedAt < 0.2) return false;
        (lookedAt, lookedIn, lookedFor) = (now, scene, what);

        // The plan as a line from a little behind the truck on, and where in which piece each point is. The last piece stays as
        // it is: Pathfinding goes on from that one.
        float at = Travelled(items[0], truck), ahead = 0f;
        var line = new List<Vector3>();
        var spots = new List<(int Item, float Along)>();
        for (int i = 0; i + 1 < items.Count && ahead < SeeAhead; i++)
        {
            float length = items[i].GetLength(), from = i == 0 ? MathF.Max(0f, at - 40f) : 0f;
            foreach (var (p, along) in Points(items[i], from, MathF.Min(length, from + SeeAhead + 40f - ahead))) { line.Add(p); spots.Add((i, along)); }
            ahead += i == 0 ? length - at : length;
            if (items[i] is RealWayItem) { line.Clear(); spots.Clear(); }      // that one is settled: from its end on
        }
        if (line.Count < 10) return false;
        int here = 0;
        for (int i = 1; i < line.Count; i++) if (SeamMath.Flat(line[i], truck) < SeamMath.Flat(line[here], truck)) here = i;
        bool Solid(Box box, float y) => scene.Covers(box.Centre, 3f) && scene.Hard.Hits(box, y, 0f, 3.7f);
        if (WayFinder.Blocked(line, Solid) is not var (first, last)) return false;
        // Not before it sees where to come back to the road, as long as there is time.
        float Run(int from, int to) { float s = 0f; for (int i = from; i < to; i++) s += Vector3.Distance(line[i], line[i + 1]); return s; }
        if (first > here && Run(here, first) > 90f && Run(last, line.Count - 1) < 130f) return false;
        var standing = Facts.Now.Standing;
        bool Taken(Vector3 p) => standing.Any(b => Vector2.DistanceSquared(b.Centre, new(p.X, p.Z)) < 9f);
        if (WayFinder.Find(line, here, truck, scene.Ways, Solid, Taken) is not { } swap)
        {
            if (first > here && told.Add(((ulong)(long)line[first].X, (ulong)(long)line[first].Z)))
                Rig.Report($"Plan repair: the route runs through something solid at {line[first].X:F0}, {line[first].Z:F0}, and no lane of the game's traffic goes past it from here");
            return false;
        }
        var (a, start) = spots[swap.From];
        var (b, end) = spots[swap.To];
        for (int i = a; i <= b; i++) if (items[i].targetLaneIndex != 0) return false;       // first the lane change

        // Only the roads it touches are taken out: the ones before and after them keep their lanes.
        var (before, begins) = Part(items[a], start, false);
        var (after, ends) = Part(items[b], end, true);
        var whole = Points(items[a], begins, start - 0.5f).Select(p => p.At).Concat(swap.Line).Concat(Points(items[b], end + 0.5f, ends).Select(p => p.At));
        var points = new List<Vector3>();
        foreach (var p in whole) if (points.Count == 0 || Vector3.Distance(points[^1], p) > 0.4f) points.Add(p);
        real = RealWayItem.Make(before?.endNode ?? items[a].startNode, after?.startNode ?? items[b].endNode, before ?? items[a].lastItem, points.ToArray());
        items.RemoveRange(a, b - a + 1);
        if (after != null) { after.lastItem = real; items.Insert(a, after); }
        items.Insert(a, real);
        real.Rest = items.Skip(a + 1).ToList();
        if (before != null) items.Insert(a, before);
        Rig.Report($"Plan repair: the road on the map runs through something solid here. Following the lane that traffic takes, up to {swap.Aside:F1} m beside it, from {swap.Line[0].X:F0}, {swap.Line[0].Z:F0} to {swap.Line[^1].X:F0}, {swap.Line[^1].Z:F0}");
        return true;
    }

    private const float SeeAhead = 330f;

    // The roads of a piece that lie wholly before (or after) a place on it, as a piece of their own, and how far along the rest
    // of it begins (or ends).
    private static (PlannedItem? Part, float Edge) Part(PlannedItem item, float along, bool after)
    {
        float length = item.GetLength();
        if (item.item is not ParsedRoadList list || list.Roads.Count < 2) return (null, after ? length : 0f);
        bool turned = (int)item.direction == 1;
        var roads = turned ? list.Roads.AsEnumerable().Reverse().ToList() : list.Roads.ToList();
        float s = 0f, edge = after ? length : 0f;
        int cut = after ? roads.Count : 0;
        for (int i = 0; i < roads.Count; i++)
        {
            float next = s + roads[i].Road.Length;
            if (!after && next <= along) (cut, edge) = (i + 1, next);
            if (after && s >= along) { (cut, edge) = (i, s); break; }
            s = next;
        }
        var part = after ? roads.Skip(cut).ToList() : roads.Take(cut).ToList();
        if (part.Count == 0) return (null, edge);
        if (turned) part.Reverse();
        var own = new ParsedRoadList(part);
        return (new PlannedItem
        {
            item = own, laneIndex = item.laneIndex, targetLaneIndex = 0, direction = item.direction, lastItem = item.lastItem, connectedRoads = item.connectedRoads,
            allowedToLaneChange = item.allowedToLaneChange, startNode = turned ? own.EndNode : own.StartNode, endNode = turned ? own.StartNode : own.EndNode,
        }, edge);
    }

    // Pathfinding threw its plan away while the truck is on such a lane, and finds no road there to start from: go on with it.
    private static bool BackOnRealWay(List<PlannedItem> items)
    {
        if (!RealWays || real is not { } way || truckNow() is not var (truck, heading, _)) return false;
        float f = way.GetFactorFor(truck), angle = heading * MathF.Tau;
        if (f is <= 0.01f or >= 0.97f || way.prefabPath!.Interpolate(f, 0f)?.Position is not { } p || way.prefabPath.Interpolate(MathF.Min(f + 0.02f, 1f), 0f)?.Position is not { } on) return false;
        if (!SeamMath.OnIt(truck, new Vector3(-MathF.Sin(angle), 0f, -MathF.Cos(angle)), p, on - p)) return false;
        items.Add(way);
        items.AddRange(way.Rest);
        return true;
    }

    // Whether its points count from the end the truck comes out of.
    private static bool Turned(PlannedItem item) => item.prefabPath is not { } path ? (int)item.direction == 1
        : (path.Interpolate(0.01f, 0f)?.Position is { } p ? SeamMath.Flat(p, item.startNode.Position) : 0f) > (path.Interpolate(0.99f, 0f)?.Position is { } q ? SeamMath.Flat(q, item.startNode.Position) : 0f);

    // Metres of it behind the truck.
    private static float Travelled(PlannedItem item, Vector3 truck)
    {
        float f = item.GetFactorFor(truck);
        return (Turned(item) ? 1f - f : f) * item.GetLength();
    }

    // Every 2 m of it in the lane it has now, in the direction of travel.
    private static IEnumerable<(Vector3 At, float Along)> Points(PlannedItem item, float from, float to)
    {
        float length = item.GetLength();
        if (length < 0.5f || to - from < 0.1f) yield break;
        int n = Math.Max(1, (int)((to - from) / 2f));
        bool turned = Turned(item);
        for (int i = 0; i <= n; i++)
        {
            float along = from + (to - from) * i / n, t = Math.Clamp(along / length, 0.0002f, 0.9998f);
            if (turned) t = 1f - t;
            Vector3? p = item.prefabPath != null ? item.prefabPath.Interpolate(t, 0f)?.Position : item.GetLane() is not { } lane ? null : item.item switch
            {
                ParsedRoadList l => l.InterpolateLane(t, lane.Item1, lane.Item2, 0f).Position,
                ParsedRoad r => r.InterpolateLane(t, lane.Item1, lane.Item2, 0f).Position,
                _ => null,
            };
            if (p is { } q) yield return (q, along);
        }
    }

    // In a junction Pathfinding cannot start: it only looks for roads. Start it on the way through that you are on.
    private static void TryRestart(List<PlannedItem> items)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (now - triedAt < 0.25 || truckNow() is not var (truck, heading, _)) return;
        triedAt = now;
        float angle = heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0f, -MathF.Cos(angle));
        var route = navigation!.GetValue(plugin) as NavigationData;

        // Only those the truck can be in, since listing the ways through one takes a while the first time.
        static bool Around(Prefab p, Vector3 at)
        {
            Vector3 middle = p.Nodes.Aggregate(Vector3.Zero, (sum, n) => sum + n.Position) / p.Nodes.Count;
            return SeamMath.Flat(middle, at) < p.Nodes.Max(n => SeamMath.Flat(n.Position, middle)) + 5f;
        }
        var junctions = ((IEnumerable)nodes!.GetValue(plugin)!).OfType<INode>().Where(n => SeamMath.Flat(n.Position, truck) < 200f)
            .SelectMany(n => new[] { n.ForwardItem as Prefab, n.BackwardItem as Prefab }).OfType<Prefab>().DistinctBy(p => p.Uid).Where(p => Around(p, truck))
            .OrderBy(p => p.Nodes.Min(n => SeamMath.Flat(n.Position, truck))).Take(4);
        if (Under(junctions, truck, forward, route) is not { } on) return;
        items.Add(Make(on.Prefab, on.Way, on.Same, null));
        Rig.Report("Plan repair: no route here because you are in a junction, started it on the way you are on");
    }

    private static (ParsedPrefab Prefab, Through Way, IEnumerable<Through> Same)? Under(IEnumerable<Prefab> junctions, Vector3 truck, Vector3 forward, NavigationData? route)
    {
        var on = new List<(ParsedPrefab Prefab, Through Way)>();
        foreach (var junction in junctions)
        {
            ParsedPrefab parsed;
            lock (CrossTraffic.FileCaches.Gate) parsed = new ParsedPrefab(junction);
            foreach (var t in All(parsed))
            {
                float f = t.Path.GetFactorForPoint(truck);
                if (f is <= 0.02f or >= 0.95f || (1f - f) * t.Path.Length < 8f) continue;
                if (t.Path.Interpolate(f, 0f)?.Position is not { } p || t.Path.Interpolate(f - 0.02f, 0f)?.Position is not { } a || t.Path.Interpolate(f + 0.02f, 0f)?.Position is not { } b) continue;
                if (SeamMath.OnIt(truck, forward, p, b - a)) on.Add((parsed, t));
            }
        }
        if (on.Count == 0) return null;
        var best = on.OrderBy(o => route?.Contains(o.Way.Out.Uid) == true ? 0 : exits.TryGetValue(o.Prefab.Prefab.Uid, out ulong was) && was == o.Way.Out.Uid ? 1 : 2)
            .ThenBy(o => o.Way.Way.CarsOnly).ThenBy(o => MathF.Abs(o.Way.Way.Turn)).First();
        return (best.Prefab, best.Way, on.Where(o => ReferenceEquals(o.Prefab, best.Prefab) && o.Way.Out.Uid == best.Way.Out.Uid).Select(o => o.Way));
    }

    // Goes on with this way through the junction. What came after it was planned from the other one.
    private static void Take(List<PlannedItem> items, int at, PrefabPath path, Vector3 from)
    {
        PlannedItem item = items[at];
        item.prefabPath = path;
        // Only the ways from this lane are left to pick from, or Pathfinding goes back to one from the other lane.
        item.otherPrefabPaths = item.otherPrefabPaths.Where(p => SeamMath.Flat(Entry(p, item.startNode), from) <= Seam).ToArray();
        items.RemoveRange(at + 1, items.Count - at - 1);
    }

    // As Pathfinding makes them.
    private static PlannedItem Make(ParsedPrefab prefab, Through way, IEnumerable<Through> same, PlannedItem? last) => new()
    {
        item = prefab,
        prefabPath = way.Path,
        otherPrefabPaths = same.Select(t => t.Path).ToArray(),
        startNode = way.In,
        endNode = way.Out,
        laneIndex = 0,
        lastItem = last!,
        direction = (Direction)(way.Out.BackwardItem?.Uid == prefab.Prefab.Uid ? 0 : 1),
    };

    private static List<Through> All(ParsedPrefab prefab)
    {
        if (ways.TryGetValue(prefab.Prefab.Uid, out var known)) return known;
        var found = new List<Through>();
        foreach (Node a in prefab.Prefab.Nodes)
            foreach (Node b in prefab.Prefab.Nodes)
            {
                if (a.Uid == b.Uid) continue;
                // The place it is given decides which half of the road it takes you to come in on, so ask for both sides of
                // the middle. The ways of the oncoming half are the ones it runs through from their end: "forward".
                foreach (float side in new[] { 3f, -3f })
                {
                    try
                    {
                        Vector3 along = Vector3.Transform(Vector3.UnitZ, a.Rotation);
                        var (main, other) = prefab.GetPathsFromNodeToNode(a, b, a.Position + new Vector3(along.Z, 0f, -along.X) * side);
                        found.AddRange(main.Concat(other).Where(p => p.Length > 1f && p.CurveDirection == Direction.Backward).Select(p => new Through(p, a, b, Of(p, a))));
                    }
                    catch { } // no lane data for these two
                }
            }
        if (ways.Count > 60) ways.Clear();
        return ways[prefab.Prefab.Uid] = found.DistinctBy(t => (t.In.Uid, t.Out.Uid, MathF.Round(t.Way.Start.X), MathF.Round(t.Way.Start.Z), MathF.Round(t.Way.End.X), MathF.Round(t.Way.End.Z), t.Way.CarsOnly)).ToList();
    }

    private static bool Small(PrefabPath path) => path.Curves.Any(c => c.AllowedVehicles == AllowedVehicles.SmallVehicles);

    private static WayThrough Of(PrefabPath path, Node from)
    {
        Vector3 At(float t, float or) => (path.Interpolate(t, 0f) ?? path.Interpolate(or, 0f))?.Position ?? default;
        Vector3 a = At(0f, 0.01f), b = At(0.06f, 0.06f), c = At(0.94f, 0.94f), d = At(1f, 0.99f);      // the very ends are not always answered
        if (SeamMath.Flat(a, from.Position) > SeamMath.Flat(d, from.Position)) (a, b, c, d) = (d, c, b, a);
        float turn = MathF.Atan2(d.Z - c.Z, d.X - c.X) - MathF.Atan2(b.Z - a.Z, b.X - a.X);
        return new WayThrough(a, d, Small(path), MathF.IEEERemainder(turn, MathF.Tau));
    }

    private static Vector3 Entry(PrefabPath path, Node from) => Of(path, from).Start;

    // Where a piece ends: a junction at the far end of its way, a road at that of the lane you are in.
    private static Vector3? Exit(PlannedItem item) => item.prefabPath is { } path ? Of(path, item.startNode).End : OnRoad(item, true, 0.3f);

    // In the lane it has now, this many metres from the end of a road, or from its start. Not a share of it: 1% of a long one is
    // metres short of it. Not by PlannedItem.Interpolate: only asking it drops some changes and sets where others begin.
    private static Vector3? OnRoad(PlannedItem item, bool end, float metres)
    {
        if (item.GetLane() is not { } lane) return null;
        float t = MathF.Min(metres / MathF.Max(item.GetLength(), 1f), 0.4f);
        if (end != ((int)item.direction == 1)) t = 1f - t;
        return item.item switch
        {
            ParsedRoadList l => l.InterpolateLane(t, lane.Item1, lane.Item2, 0f).Position,
            ParsedRoad r => r.InterpolateLane(t, lane.Item1, lane.Item2, 0f).Position,
            _ => null,
        };
    }

    private static (ulong, ulong) Key(PlannedItem a, PlannedItem b) => (Uid(a), Uid(b));

    private static ulong Uid(PlannedItem i) => i.item switch
    {
        ParsedPrefab p => p.Prefab.Uid,
        ParsedRoadList { Roads.Count: > 0 } l => l.Roads[(int)i.direction == 1 ? 0 : ^1].Road.Uid,
        ParsedRoad r => r.Road.Uid,
        _ => 0,
    };
}
