using System.Globalization;
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace Autonomy;

/// <summary>
///  Every place on the map where the game wants something from you: delivery points, parking bays, fuel, service, rest,
///  garages, dealers, ferries, tolls. Built once, then only read (safe from any thread).
///
///  Three ways to get one, best first: From(MapData.MapItems.Values) when ETS2LA has the whole map in memory; Load, from the
///  file an earlier Scan left; Scan, which reads the map files itself and takes over half a minute.
/// </summary>
public sealed class SpotIndex
{
    private const int Format = 1;
    private const float Bucket = 1000f;

    /// <summary>
    ///  How close the truck must be, metres. The map does not say (only tolls carry a range), so this is a careful guess: the
    ///  mark on the ground looks about 3 m wide, and a garage was bought with the nose 1.3 m from its point.
    /// </summary>
    public const float Close = 3f;

    private readonly MapSpot[] all;
    private readonly Dictionary<(int, int), List<int>> grid = new();
    private readonly Dictionary<(string, string), MapSpot> delivery = new();
    private readonly ILookup<(string, string), MapSpot> bays;

    public SpotIndex(IEnumerable<MapSpot> spots)
    {
        all = spots.ToArray();
        for (int i = 0; i < all.Length; i++)
        {
            var key = Key(all[i].Flat);
            if (!grid.TryGetValue(key, out var list)) grid[key] = list = new();
            list.Add(i);
            if (all[i].Kind == SpotKind.Delivery) delivery.TryAdd((all[i].Company, all[i].City), all[i]);
        }
        bays = all.Where(s => s.Kind is SpotKind.UnloadBay or SpotKind.LoadBay).ToLookup(s => (s.Company, s.City));
    }

    public IReadOnlyList<MapSpot> All => all;
    public int Companies => delivery.Count;

    private static (int, int) Key(Vector2 p) => ((int)MathF.Floor(p.X / Bucket), (int)MathF.Floor(p.Y / Bucket));

    // ---------------------------------------------------------------- finding

    /// <summary>
    ///  The mark in a company's yard, where a job ends. Without a loaded job the same mark offers jobs instead. Names as
    ///  telemetry has them (configString.compDstId and cityDstId). Null when the map has no such company.
    /// </summary>
    public MapSpot? Delivery(string? company, string? city) => company != null && city != null ? delivery.GetValueOrDefault((company, city)) : null;

    /// <summary>The bays you may be sent to: easy ones first. Which one the game picks is not in the map.</summary>
    /// <param name="load">Where trailers wait to be picked up, instead of where they are dropped.</param>
    public IReadOnlyList<MapSpot> Bays(string company, string city, bool load = false) =>
        bays[(company, city)].Where(s => s.Kind == (load ? SpotKind.LoadBay : SpotKind.UnloadBay)).OrderBy(s => s.Level).ToList();

    /// <summary>Spots around a place, nearest first; of all kinds when none are named.</summary>
    public List<MapSpot> Near(Vector2 at, float radius, params SpotKind[] kinds)
    {
        var found = new List<(float D, MapSpot S)>();
        var (x0, z0) = Key(at - new Vector2(radius));
        var (x1, z1) = Key(at + new Vector2(radius));
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++)
                if (grid.TryGetValue((x, z), out var list))
                    foreach (int i in list)
                    {
                        float d = Vector2.Distance(all[i].Flat, at);
                        if (d <= radius && (kinds.Length == 0 || kinds.Contains(all[i].Kind))) found.Add((d, all[i]));
                    }
        return found.OrderBy(f => f.D).Select(f => f.S).ToList();
    }

    /// <summary>
    ///  Services along the planned route, nearest first, one per place. A station has several pumps: the nearest one stands for it.
    /// </summary>
    /// <param name="route">NavigationProvider's entries as places: the node's position and its distanceToEnd.</param>
    /// <param name="routeLeft">
    ///  What telemetry calls the distance left (km). Distances are shares of this, so it does not matter what distanceToEnd counts in.
    /// </param>
    /// <param name="aside">How far off the route still counts, metres: motorway services lie 50 to 100 m away from it.</param>
    /// <param name="leftHand">Traffic keeps left here.</param>
    public List<RouteStop> AlongRoute(IEnumerable<(Vector3 At, float ToEnd)> route, Vector2 truck, float routeLeft,
                                      IReadOnlyCollection<SpotKind>? kinds = null, float aside = 150f, bool leftHand = false)
    {
        kinds ??= new[] { SpotKind.Fuel, SpotKind.Rest, SpotKind.Service, SpotKind.WeighStation };
        var line = route.OrderByDescending(r => r.ToEnd).ToList();
        var stops = new List<RouteStop>();
        if (line.Count < 2 || routeLeft <= 0f) return stops;

        // The nearest piece of the route to a point: how far off, on which side, and the distance to the end there.
        static (float Off, float Side, float ToEnd) Beside(Vector2 p, (Vector3 At, float ToEnd) a, (Vector3 At, float ToEnd) b)
        {
            Vector2 from = new(a.At.X, a.At.Z), d = new Vector2(b.At.X, b.At.Z) - from;
            float len = d.Length();
            if (len < 0.1f) return (Vector2.Distance(p, from), 0f, a.ToEnd);
            float t = Math.Clamp(Vector2.Dot(p - from, d) / (len * len), 0f, 1f);
            Vector2 off = p - (from + d * t);
            return (off.Length(), Vector2.Dot(off, new Vector2(-d.Y, d.X) / len), a.ToEnd + (b.ToEnd - a.ToEnd) * t);
        }

        // A ferry is one long jump: nothing on the way there.
        bool Jump(int i) => Vector2.Distance(new(line[i].At.X, line[i].At.Z), new(line[i + 1].At.X, line[i + 1].At.Z)) > 4000f;

        float here = 0f, best = float.MaxValue;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            var (off, _, toEnd) = Beside(truck, line[i], line[i + 1]);
            if (off < best) { best = off; here = toEnd; }
        }
        if (best > 1000f || here <= 0f) return stops;

        var nearest = new Dictionary<ulong, (float Off, float Side, float ToEnd, MapSpot Spot)>();
        for (int i = 0; i + 1 < line.Count; i++)
        {
            if (line[i + 1].ToEnd > here || Jump(i)) continue;
            Vector2 a = new(line[i].At.X, line[i].At.Z), b = new(line[i + 1].At.X, line[i + 1].At.Z);
            foreach (var spot in Near((a + b) / 2f, Vector2.Distance(a, b) / 2f + aside))
            {
                if (!kinds.Contains(spot.Kind)) continue;
                var (off, side, toEnd) = Beside(spot.Flat, line[i], line[i + 1]);
                if (off > aside || toEnd > here || nearest.TryGetValue(spot.Uid, out var was) && was.Off <= off) continue;
                nearest[spot.Uid] = (off, side, toEnd, spot);
            }
        }
        foreach (var n in nearest.Values.OrderBy(n => n.Off))
            if (!stops.Any(s => s.Spot.Kind == n.Spot.Kind && Vector2.Distance(s.Spot.Flat, n.Spot.Flat) < 120f && MathF.Sign(s.Side) == MathF.Sign(n.Side)))
                stops.Add(new RouteStop(n.Spot, (here - n.ToEnd) / here * routeLeft, n.Side, (leftHand ? -n.Side : n.Side) < -30f));
        return stops.OrderBy(s => s.Ahead).ToList();
    }

    // ---------------------------------------------------------------- building

    /// <summary>
    ///  From map items already in memory: MapData.MapItems.Values, or SceneLoader.Around for just the surroundings. ETS2LA
    ///  keeps companies and services only at its highest map detail, so look at Companies before relying on it.
    /// </summary>
    public static SpotIndex From(IEnumerable<MapItem> items) => new(items.Where(Useful).SelectMany(Read));

    private static bool Useful(MapItem item) => item is PrefabSlaveItem or Ferry or Trigger;

    /// <summary>
    ///  Reads the whole map. Over half a minute on a laptop, so only on a background thread of low priority, and only once: Save it.
    /// </summary>
    /// <param name="files">
    ///  Its own reader (SceneFiles), not the one ETS2LA shares: two threads on that one get each other's bytes.
    /// </param>
    public static SpotIndex Scan(IFileSystem files, string map = "europe", CancellationToken stop = default, Action<float>? progress = null)
    {
        var bases = new BaseFiles(files);
        var sectors = bases.GetFiles($"/map/{map}").Select(f => f[(f.LastIndexOf('/') + 1)..]).Where(f => f.EndsWith(".base") && f.Length == 18)
                           .Select(f => (X: Number(f, 3), Z: Number(f, 8))).Where(s => s.X != null && s.Z != null)
                           .Select(s => new SectorCoordinate(s.X!.Value, s.Z!.Value)).Distinct().ToArray();
        var spots = new List<MapSpot>();
        const int batch = 16;   // more at once is no faster and takes more memory
        for (int i = 0; i < sectors.Length; i += batch)
        {
            stop.ThrowIfCancellationRequested();
            var part = new SpotsOnly();
            part.Read($"/map/{map}.mbd", bases, sectors.Skip(i).Take(batch).ToArray());
            spots.AddRange(part.MapItems.Values.SelectMany(Read));
            progress?.Invoke(MathF.Min(1f, (i + batch) / (float)sectors.Length));
        }
        return new(spots);
    }

    private static int? Number(string name, int at) => int.TryParse(name.AsSpan(at, 5), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out int n) ? n : null;

    // Keeps only what this class needs, so 47,000 junctions and all the scenery are dropped as they are read.
    private sealed class SpotsOnly : Map
    {
        protected override bool PostProcessItem(MapItem item) => Useful(item);
    }

    // Everything needed is in the .base files. Leaving out the others takes two thirds off the time.
    private sealed class BaseFiles : IFileSystem
    {
        private readonly IFileSystem files;
        private readonly Dictionary<string, IList<string>> lists = new();
        public BaseFiles(IFileSystem files) => this.files = files;
        private static bool Skip(string path) => path.EndsWith(".aux") || path.EndsWith(".snd") || path.EndsWith(".data") || path.EndsWith(".layer");
        public char DirectorySeparator => files.DirectorySeparator;
        public bool FileExists(string path) => !Skip(path) && files.FileExists(path);
        public bool DirectoryExists(string path) => files.DirectoryExists(path);
        public IList<string> GetFiles(string path) => lists.TryGetValue(path, out var known) ? known : lists[path] = files.GetFiles(path);
        public byte[] ReadAllBytes(string path) => files.ReadAllBytes(path);
        public string ReadAllText(string path) => files.ReadAllText(path);
        public string ReadAllText(string path, Encoding encoding) => files.ReadAllText(path, encoding);
        public Stream Open(string path) => files.Open(path);
        public string GetParent(string path) => files.GetParent(path);
    }

    private static Vector3 Facing(INode node) => Vector3.Transform(-Vector3.UnitZ, node.Rotation);

    /// <summary>The spots of one map item: none for most, one for a fuel pump, a couple of dozen for a company.</summary>
    public static IEnumerable<MapSpot> Read(MapItem item)
    {
        MapSpot At(SpotKind kind, INode node, string label, ulong uid, float radius = Close) => new(kind, node.Position, Facing(node), radius, label, uid);
        switch (item)
        {
            case Company { Node: not null } c:
            {
                string company = c.CompanyName.ToString(), city = c.CityName.ToString(), label = $"{company}, {city}";
                // Its own node, not the CompanyPoint of the yard's prefab: the two agree in 1150 of 1210 yards, and in the others
                // the map makers moved the node.
                yield return At(SpotKind.Delivery, c.Node, label, c.Uid) with { Company = company, City = city };
                foreach (var p in c.SpawnPoints)
                    if (p.Node != null)
                        yield return At(p.DepotType == CompanyDepotType.Load ? SpotKind.LoadBay : SpotKind.UnloadBay, p.Node, label, p.Node.Uid)
                            with { Company = company, City = city, Level = (int)p.Difficulty + 1, TrailerLength = p.TrailerLength };
                break;
            }
            case FuelPump { Node: not null } f:   // the pump of a garage you own, not a station
                yield return At(SpotKind.GarageFuel, f.Node, "Garage pump", f.Uid);
                break;
            case Service { Node: not null } s:
            {
                (SpotKind, string)? kind = s.ServiceType switch
                {
                    ServiceType.GasStation => (SpotKind.Fuel, "Fuel"),
                    ServiceType.ServiceStation => (SpotKind.Service, "Service"),
                    ServiceType.TruckDealer => (SpotKind.Dealer, "Truck dealer"),
                    ServiceType.Parking => (SpotKind.Rest, "Rest"),
                    ServiceType.Recruitment => (SpotKind.Recruitment, "Recruitment agency"),
                    ServiceType.WeighStation or ServiceType.WeighStationCat => (SpotKind.WeighStation, "Weigh station"),
                    _ => null,
                };
                if (kind is var (k, label)) yield return At(k, s.Node, label, s.Uid);
                break;
            }
            case Garage { Node: not null } g:
                yield return At(g.IsBuyPoint ? SpotKind.GarageBuy : SpotKind.Garage, g.Node, $"Garage, {g.CityName}", g.Uid) with { City = g.CityName.ToString() };
                break;
            case Ferry { Node: not null } f:
                yield return At(f.TrainTransport ? SpotKind.Train : SpotKind.Ferry, f.Node, $"{(f.TrainTransport ? "Train" : "Ferry")}, {f.Port}", f.Uid);
                break;
            case Trigger { Nodes.Count: > 0 } t when t.Actions.Any(a => a.Name.ToString().StartsWith("toll_")):
            {
                // One node with a range, or an area: then its middle.
                Vector3 middle = t.Nodes.Aggregate(Vector3.Zero, (sum, n) => sum + n.Position) / t.Nodes.Count;
#pragma warning disable CS0612 // TruckLib calls Range obsolete, but the map's tolls still use it
                float radius = t.Nodes.Count == 1 ? t.Range : t.Nodes.Min(n => Vector3.Distance(n.Position, middle));
#pragma warning restore CS0612
                yield return new(SpotKind.Toll, middle, Facing(t.Nodes[0]), radius > 0f ? radius : Close, "Toll", t.Uid);
                break;
            }
        }
    }

    // ---------------------------------------------------------------- the file

    /// <summary>What a saved index must match to be used: game version, map, and the mods, as those move things.</summary>
    public static string Stamp(string gameVersion, string map, IEnumerable<string>? mods = null) =>
        string.Join("|", new[] { Format.ToString(CultureInfo.InvariantCulture), gameVersion, map }.Concat(mods ?? Array.Empty<string>()));

    public void Save(string path, string stamp)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        string fresh = path + ".new";   // so a crash half way leaves no broken file behind
        using (var stream = File.Create(fresh))
        using (var w = new Utf8JsonWriter(stream))
        {
            var words = new Dictionary<string, int>();
            int Word(string s) => words.TryGetValue(s, out int i) ? i : words[s] = words.Count;
            w.WriteStartObject();
            w.WriteString("stamp", stamp);
            w.WriteStartArray("spots");
            foreach (var s in all)
            {
                w.WriteStartArray();
                w.WriteNumberValue((int)s.Kind);
                foreach (float v in new[] { s.At.X, s.At.Y, s.At.Z }) w.WriteNumberValue(Math.Round((decimal)v, 2));
                foreach (float v in new[] { s.Forward.X, s.Forward.Y, s.Forward.Z }) w.WriteNumberValue(Math.Round((decimal)v, 4));
                w.WriteNumberValue(Math.Round((decimal)s.Radius, 1));
                w.WriteNumberValue(s.Uid);
                w.WriteNumberValue(Word(s.Label)); w.WriteNumberValue(Word(s.Company)); w.WriteNumberValue(Word(s.City));
                w.WriteNumberValue(s.Level); w.WriteNumberValue(s.TrailerLength);
                w.WriteEndArray();
            }
            w.WriteEndArray();
            w.WriteStartArray("words");
            foreach (string s in words.OrderBy(p => p.Value).Select(p => p.Key)) w.WriteStringValue(s);
            w.WriteEndArray();
            w.WriteEndObject();
        }
        File.Move(fresh, path, true);
    }

    /// <summary>Null when there is no such file, it is broken, or it was made for another game version, map or set of mods.</summary>
    public static SpotIndex? Load(string path, string stamp)
    {
        try
        {
            if (!File.Exists(path)) return null;
            using var doc = JsonDocument.Parse(File.ReadAllBytes(path));
            if (doc.RootElement.GetProperty("stamp").GetString() != stamp) return null;
            var words = doc.RootElement.GetProperty("words").EnumerateArray().Select(w => w.GetString()!).ToArray();
            var spots = new List<MapSpot>();
            foreach (var row in doc.RootElement.GetProperty("spots").EnumerateArray())
            {
                float F(int i) => row[i].GetSingle();
                int I(int i) => row[i].GetInt32();
                spots.Add(new((SpotKind)I(0), new(F(1), F(2), F(3)), new(F(4), F(5), F(6)), F(7), words[I(9)], row[8].GetUInt64(), words[I(10)], words[I(11)], I(12), I(13)));
            }
            return new(spots);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or JsonException or KeyNotFoundException or InvalidOperationException or FormatException or IndexOutOfRangeException) { return null; }
    }

    // ---------------------------------------------------------------- close by

    private static readonly Regex profile = new(@"^\s*tr_semaphore_profile\s*:\s*tr_sem_prof\.(\w+)", RegexOptions.Compiled);
    private static readonly Regex manual = new(@"^\s*type\[\d*\]\s*:\s*barrier_manual\b", RegexOptions.Compiled);

    /// <summary>The barrier types that only open for Enter, from the game's own list: borders, tolls, some gates. Read once and keep.</summary>
    public static HashSet<string> ManualBarriers(IFileSystem files)
    {
        var found = new HashSet<string>();
        foreach (string file in files.GetFiles("/def/world"))
        {
            string name = file[(file.LastIndexOf('/') + 1)..];
            if (!name.StartsWith("semaphore_profile.")) continue;
            string token = "";
            foreach (string line in files.ReadAllText("/def/world/" + name).Split('\n'))
            {
                if (profile.Match(line) is { Success: true } p) token = p.Groups[1].Value;
                else if (token != "" && manual.IsMatch(line)) found.Add(token);
            }
        }
        return found;
    }

    /// <summary>
    ///  Barriers around a place that wait for Enter: where the barrier itself stands. How far before it the game listens is not
    ///  in the map. For showing; opening them is Toll's job. Reads the game's files: background thread only.
    /// </summary>
    public static List<MapSpot> Barriers(SceneLoader scene, IReadOnlySet<string> manualTypes, Vector2 at, float radius)
    {
        var spots = new List<MapSpot>();
        foreach (var item in scene.Around(at, radius))
        {
            if (item is not Prefab { Nodes.Count: > 0 } p || Vector2.Distance(new(p.Nodes[0].Position.X, p.Nodes[0].Position.Z), at) > radius + 250f) continue;
            if (scene.Descriptor(p.Model.ToString()) is not { } d || SceneLoader.Place(p, d) is not { } place) continue;
            foreach (var s in d.Semaphores)
            {
                if (s.Type.ToString() == "ModelOnly" || !manualTypes.Contains(s.Profile.ToString())) continue;   // some arms are only for show
                Vector3 here = place(s.Position), facing = place(s.Position + Vector3.Transform(-Vector3.UnitZ, s.Rotation)) - here;
                if (Vector2.Distance(new(here.X, here.Z), at) <= radius) spots.Add(new(SpotKind.Barrier, here, facing, Close, "Barrier", p.Uid));
            }
        }
        return spots;
    }


    /// <summary>
    ///  The lanes of the junctions, yards and services around a place, in world coordinates, for ApproachPlanner. Most company
    ///  yards have none. Reads the game's files: background thread only.
    /// </summary>
    public static List<Vector3[]> Lanes(SceneLoader scene, Vector2 at, float radius)
    {
        var lines = new List<Vector3[]>();
        foreach (var item in scene.Around(at, radius))
        {
            if (item is not Prefab { Nodes.Count: > 0 } p || Vector2.Distance(new(p.Nodes[0].Position.X, p.Nodes[0].Position.Z), at) > radius + 250f) continue;
            if (scene.Descriptor(p.Model.ToString()) is not { } d || SceneLoader.Place(p, d) is not { } place) continue;
            foreach (var curve in d.NavCurves)
            {
                var line = Points(curve).Select(place).ToArray();
                if (line.Any(q => Vector2.Distance(new(q.X, q.Z), at) <= radius)) lines.Add(line);
            }
        }
        return lines;
    }

    private static IEnumerable<Vector3> Points(NavCurve curve)
    {
        Vector3 a = curve.StartPosition, b = curve.EndPosition;
        float length = Vector3.Distance(a, b);
        Vector3 Way(Quaternion rotation)
        {
            Vector3 t = Vector3.Transform(Vector3.UnitZ, rotation);
            return (Vector3.Dot(t, b - a) < 0 ? -t : t) * length;
        }
        Vector3 ta = Way(curve.StartRotation), tb = Way(curve.EndRotation);
        int steps = Math.Max(2, (int)(length / 2f));
        for (int i = 0; i <= steps; i++)
        {
            float t = (float)i / steps, t2 = t * t, t3 = t2 * t;
            yield return a * (2 * t3 - 3 * t2 + 1) + ta * (t3 - 2 * t2 + t) + b * (-2 * t3 + 3 * t2) + tb * (t3 - t2);
        }
    }
}
