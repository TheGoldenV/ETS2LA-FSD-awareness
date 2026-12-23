using System.Globalization;
using System.Numerics;
using System.Text.RegularExpressions;
using TruckLib;

namespace Autonomy;

/// <summary>A box along the axes of a model (X right, Y up, Z to the back), from its lowest corner to its highest.</summary>
public readonly record struct Extent(Vector3 Min, Vector3 Max)
{
    public static readonly Extent None = new(new Vector3(float.MaxValue), new Vector3(float.MinValue));

    public bool Empty => Min.X > Max.X;
    public Vector3 Size => Empty ? Vector3.Zero : Max - Min;

    public Extent With(Vector3 p) => new(Vector3.Min(Min, p), Vector3.Max(Max, p));
    public Extent With(Extent o) => o.Empty ? this : Empty ? o : new(Vector3.Min(Min, o.Min), Vector3.Max(Max, o.Max));

    /// <summary>The box around this one after turning it and then moving it.</summary>
    public Extent Moved(Vector3 by, Quaternion turn)
    {
        if (Empty) return this;
        var moved = None;
        for (int i = 0; i < 8; i++)
            moved = moved.With(by + Vector3.Transform(new Vector3((i & 1) == 0 ? Min.X : Max.X, (i & 2) == 0 ? Min.Y : Max.Y, (i & 4) == 0 ? Min.Z : Max.Z), turn));
        return moved;
    }
}

/// <summary>What telemetry tells about one trailer. Unknown texts are "", unknown wheels an empty list.</summary>
/// <param name="Id">conString.id</param>
/// <param name="Accessory">conString.cargoAccessoryId</param>
/// <param name="Index">Which trailer behind the truck, from 0, of Count.</param>
/// <param name="Hook">comVector.hookPosition</param>
/// <param name="Wheels">comVector.wheelPositions, the first comUI.wheelCount of them.</param>
public sealed record TrailerKey(string Id, string Accessory, string BodyType, string ChainType, int Index, int Count, Vector3 Hook, Vector3[] Wheels);

/// <summary>
///  How much room one trailer takes with what is on it. Metres; Front and Rear along its own forward axis from its origin,
///  like Unit.Front and Unit.Rear (Rear is below 0).
/// </summary>
/// <param name="Left">From the trailer's middle to its leftmost point. A load can stick out on one side only.</param>
/// <param name="Height">Highest point above the road.</param>
/// <param name="FrontOverhang">How far the load sticks out ahead of the trailer itself.</param>
/// <param name="Floor">Underside of a load that sticks out sideways, above the road: rails lower than this pass below it. 0 when nothing sticks out.</param>
/// <param name="LoadWidth">Width of the load alone; 0 when it is inside the trailer or there is none.</param>
/// <param name="Sure">Found in the game's files, not guessed.</param>
public sealed record LoadBox(float Left, float Right, float Height, float Front, float Rear, float FrontOverhang, float RearOverhang, float Floor, float LoadWidth, string Name, bool Sure)
{
    public const float WideOver = 2.7f, HighOver = 4.2f, LongOver = 15.5f;

    /// <summary>Half the room it needs when its middle is on the line.</summary>
    public float HalfWidth => MathF.Max(Left, Right);
    public float Length => Front - Rear;
    /// <summary>An oversize load. (Not the trailer: an empty low bed of your own is 3.2 m to the game's collisions. HalfWidth has that.)</summary>
    public bool Wide => LoadWidth > WideOver;
    public bool High => Height > HighOver;
    public bool Long => Length > LongOver;

    /// <summary>An ordinary semi-trailer: what to assume when nothing is known.</summary>
    public static readonly LoadBox Standard = new(1.275f, 1.275f, 4f, 6.8f, -6.8f, 0f, 0f, 0f, 0f, "", false);

    /// <summary>Puts trailer and load (both in the trailer's coordinates, road at Y 0) into one box.</summary>
    public static LoadBox Of(Extent trailer, Extent load, string name, bool sure)
    {
        var all = trailer.With(load);
        if (all.Empty) return Standard with { Name = name };
        bool both = !trailer.Empty && !load.Empty;
        bool out_ = both && (load.Min.X < trailer.Min.X - 0.1f || load.Max.X > trailer.Max.X + 0.1f);
        return new(-all.Min.X, all.Max.X, all.Max.Y, -all.Min.Z, -all.Max.Z,
            both ? MathF.Max(0f, trailer.Min.Z - load.Min.Z) : 0f, both ? MathF.Max(0f, load.Max.Z - trailer.Max.Z) : 0f,
            out_ ? MathF.Max(0f, load.Min.Y) : 0f, load.Size.X, name, sure);
    }
}

/// <summary>
///  Reads the shape the game itself collides with (.pmc files): a list of boxes, balls and rods per variant. They are a few
///  hundred bytes, where the visible model is megabytes and has lamps, shadows and warning signs around it.
/// </summary>
public static class Hull
{
    /// <summary>The box around everything solid in a variant (the first one if it has no such variant). Null if it cannot be read.</summary>
    public static Extent? Read(byte[] file, string variant = "default")
    {
        int Int(int at) => BitConverter.ToInt32(file, at);
        float Num(int at) => BitConverter.ToSingle(file, at);
        Vector3 Vec(int at) => new(Num(at), Num(at + 4), Num(at + 8));
        try
        {
            if (file.Length < 0x28 || Int(0) != 6) return null;
            int variants = Int(8), pieces = Int(16), names = Int(24), pieceTable = Int(32), lists = Int(36), which = 0;
            for (int v = 0; v < variants; v++)
                if (Token.TokenToString(BitConverter.ToUInt64(file, names + 8 * v)) == variant) which = v;
            var all = Extent.None;
            for (int at = Int(lists + 4 * which); at + 8 <= file.Length;)
            {
                int type = Int(at), size = Int(at + 4);
                if (size <= 0) break; // the end mark: 6, -1
                Vector3 middle = Vec(at + 24);
                Quaternion turn = size >= 52 ? new(Num(at + 40), Num(at + 44), Num(at + 48), Num(at + 36)) : Quaternion.Identity;
                switch (type)
                {
                    case 1: // box: full sizes
                        all = all.With(new Extent(Vec(at + 52) / -2f, Vec(at + 52) / 2f).Moved(middle, turn));
                        break;
                    case 2: // ball: radius
                        all = all.With(new Extent(middle - new Vector3(Num(at + 36)), middle + new Vector3(Num(at + 36))));
                        break;
                    case 3: // rod with round ends: radius, length along its own Z
                    case 7: // the same with flat ends
                        float r = Num(at + 52), half = Num(at + 56) / 2f;
                        Vector3 axis = Vector3.Transform(Vector3.UnitZ, turn), reach = Vector3.Abs(axis) * half
                            + (type == 3 ? new Vector3(r) : r * Vector3.SquareRoot(Vector3.Max(Vector3.Zero, Vector3.One - axis * axis)));
                        all = all.With(new Extent(middle - reach, middle + reach));
                        break;
                    case 8: // any other shape: a list of corners
                        int piece = Int(at + 52);
                        if (piece < 0 || piece >= pieces) return null;
                        int count = Int(pieceTable + 16 * piece + 4), from = Int(pieceTable + 16 * piece + 8);
                        for (int i = 0; i < count; i++) all = all.With(middle + Vector3.Transform(Vec(from + 12 * i), turn));
                        break;
                    default: return null;
                }
                at += size;
            }
            return all.Empty ? null : all;
        }
        catch (Exception e) when (e is ArgumentException or IndexOutOfRangeException) { return null; }
    }
}

/// <summary>
///  Finds the outer size of a trailer and its load in the game's own files, from the names telemetry gives. The definitions
///  say which models a trailer and a cargo are made of and where the cargo stands on it. The sizes written in the cargo
///  definitions are not used: for the really big loads they are cut down to 2.49 m so that the game lets them on the trailer.
///  Slow the first time (reads models), so use it from one background thread; it remembers its answers. Never throws.
/// </summary>
public sealed class LoadSize
{
    private readonly IFileSystem files;
    private readonly Dictionary<string, LoadBox> known = new();
    private readonly Dictionary<string, List<Unit>> texts = new();
    private readonly Dictionary<string, Shell?> shells = new();
    private List<Parts>? company;

    /// <summary>What went wrong while reading, for the log (first few only).</summary>
    public List<string> Problems { get; } = new();

    public LoadSize(IFileSystem files) => this.files = files;

    /// <summary>One block of a definition file.</summary>
    private sealed record Unit(string Type, string Name, List<(string Key, string Value)> Values)
    {
        public string? One(string key) => Values.LastOrDefault(v => v.Key == key).Value;
        public IEnumerable<string> All(string key) => Values.Where(v => v.Key == key).Select(v => v.Value);
    }

    /// <summary>One trailer as the definitions put it together. Index: its place in a road train of Count.</summary>
    private sealed record Parts(string Name, string Definition, string Chassis, string? Body, int Index, int Count);

    /// <summary>A model: its solid size and its named spots.</summary>
    private sealed record Shell(Extent Solid, Dictionary<string, Vector3> Spots);

    private void Problem(string text) { if (Problems.Count < 12) Problems.Add(text); }

    /// <param name="cargoId">configString.cargoId</param>
    /// <param name="loaded">configBool.isCargoLoaded</param>
    public LoadBox Of(TrailerKey trailer, string cargoId, bool loaded)
    {
        string cargo = loaded ? Plain(cargoId, "cargo.") : "";
        string key = $"{trailer.Id}|{trailer.Accessory}|{trailer.BodyType}|{trailer.ChainType}|{trailer.Index}/{trailer.Count}|{trailer.Hook}|{string.Join(' ', trailer.Wheels)}|{cargo}";
        if (known.TryGetValue(key, out var box)) return box;
        try { box = Find(trailer, cargo); }
        catch (Exception e) { Problem($"{trailer.Id}, {cargo}: {e.Message}"); box = Guess(trailer) with { Name = cargo }; }
        return known[key] = box;
    }

    private LoadBox Find(TrailerKey trailer, string cargo)
    {
        var options = Options(trailer, cargo);
        if (options.Count == 0)
        {
            // The trailer is unknown (a mod?): the usual one, with the load on a usual deck.
            var bare = Guess(trailer);
            var (on, _) = Load(cargo, Plain(trailer.Accessory), null, null, bare);
            if (on.Empty) return bare with { Name = cargo };
            var usual = new Extent(new(-bare.Left, 0f, -bare.Front), new(bare.Right, 1.2f, -bare.Rear));
            return LoadBox.Of(usual, on, cargo, false);
        }
        var trailerSize = Extent.None;
        var loadSize = Extent.None;
        var sizes = new List<Vector3>();
        bool allowed = false;
        foreach (var p in options)
        {
            var (empty, load, meant) = Together(p, cargo, trailer);
            if (empty.Empty) continue;
            allowed |= meant;
            trailerSize = trailerSize.With(empty);
            loadSize = loadSize.With(load);
            sizes.Add(empty.With(load).Max - new Vector3(empty.With(load).Min.X, 0f, 0f));
        }
        if (sizes.Count == 0) return Guess(trailer) with { Name = cargo };
        // Several trailers can fit the names (yours and a company's of the same make): the largest counts, and it is only a
        // guess when they differ a lot. So is a load on a trailer the game would not put it on.
        bool same = sizes.Max(s => s.X) - sizes.Min(s => s.X) < 0.7f && sizes.Max(s => s.Y) - sizes.Min(s => s.Y) < 0.5f;
        string name = cargo == "" ? options[0].Name : $"{cargo} on {options[0].Name}";
        return LoadBox.Of(trailerSize, loadSize, name, same && allowed);
    }

    /// <summary>The usual trailer, as long as its hitch and wheels say.</summary>
    private static LoadBox Guess(TrailerKey trailer) => trailer.Wheels.Length == 0 ? LoadBox.Standard
        : LoadBox.Standard with { Front = MathF.Max(-trailer.Hook.Z, 0f) + 1.6f, Rear = -trailer.Wheels.Max(w => w.Z) - 2.8f };

    // ---- which trailer ----

    private static string Plain(string id, params string[] starts)
    {
        id = (id ?? "").Trim().ToLowerInvariant().TrimStart('.');
        foreach (string start in starts) if (id.StartsWith(start)) id = id[start.Length..];
        return id;
    }

    /// <summary>All trailers the names can mean, narrowed down by hitch and wheels.</summary>
    private List<Parts> Options(TrailerKey trailer, string cargo)
    {
        string id = Plain(trailer.Id, "trailer.", "trailer_def.", "vehicle.", "chassis.", "traffic.");
        var found = new List<Parts>();
        if (id != "")
        {
            string[] words = id.Split('.');
            if (words.Length >= 2) found.AddRange(Owned(words[0] + "." + words[1], words.Length > 2 ? words[2] : "").Where(p => Fits(p.Definition, id)));
            found.AddRange(Company().Where(p => p.Name == id || Fits(p.Definition, id)));
        }
        // Special transports and car carriers: the cargo says which trailer it comes with.
        if (found.Count == 0 && cargo != "")
        {
            var names = Dir("/def/cargo/" + cargo).SelectMany(Text).Where(u => u.Type == "trailer_def").Select(u => Plain(u.One("trailer") ?? "", "trailer.")).ToHashSet();
            found.AddRange(Company().Where(p => names.Contains(p.Name)));
        }
        bool byWheels = false;
        if (found.Count == 0 && id == "" && trailer.Wheels.Length > 0)
        {
            // No name at all: look for a chassis with its wheels in the same places. That reads every trailer in the game (most
            // of a minute), so not for a name we do not know: that one is from a mod and would not be found anyway.
            var series = Dir("/def/vehicle/trailer_defs").Select(f => File(f).Split('.')).Where(w => w.Length > 4).Select(w => w[0] + "." + w[1]).Distinct();
            found = series.SelectMany(s => Owned(s)).Concat(Company()).Where(p => Stands(p, trailer)).ToList();
            byWheels = true;
        }
        found = Narrow(found, p => p.Count == trailer.Count && p.Index == trailer.Index);
        if (!byWheels && trailer.Wheels.Length > 0) found = Narrow(found, p => Stands(p, trailer));
        string type = Plain(trailer.BodyType);
        if (type != "") found = Narrow(found, p => p.Body == null || Text(p.Body).Any(u => u.One("body_type") == type));
        if (cargo != "") found = Narrow(found, p => Carries(p, cargo));
        return found.DistinctBy(p => (p.Chassis, p.Body)).ToList();
    }

    // A clue that rules out everything is a wrong clue.
    private static List<Parts> Narrow(List<Parts> all, Func<Parts, bool> rule)
    {
        if (all.Count < 2) return all;
        var some = all.Where(rule).ToList();
        return some.Count > 0 ? some : all;
    }

    /// <summary>"scs.box.single_3" fits "scs.box.single_3.curtain".</summary>
    private static bool Fits(string definition, string id) => definition == id || definition.StartsWith(id + ".") || id.StartsWith(definition + ".") && definition != "";

    /// <summary>Hitch and wheels in the same places?</summary>
    private bool Stands(Parts p, TrailerKey trailer)
    {
        if (Part(p.Chassis) is not { } shell) return false;
        var wheels = shell.Spots.Where(s => s.Key.StartsWith("wheel_")).Select(s => s.Value).ToList();
        if (wheels.Count != trailer.Wheels.Length) return false;
        if (shell.Spots.TryGetValue("hook", out var hook) && MathF.Abs(hook.Z - trailer.Hook.Z) > 0.1f) return false;
        return trailer.Wheels.All(w => wheels.Any(o => MathF.Abs(o.X - w.X) < 0.1f && MathF.Abs(o.Z - w.Z) < 0.1f));
    }

    /// <summary>Has this trailer a place for the cargo? One that says nothing about it: maybe.</summary>
    private bool Carries(Parts p, string cargo)
    {
        if (p.Body == null || Text(p.Body).FirstOrDefault(u => u.Type == "accessory_trailer_body_data") is not { } body) return true;
        var methods = body.All("cargo_loading_methods[]").ToList();
        return methods.Count == 0 || Ways(cargo).Any(w => methods.Contains(w.One("loading_method") ?? "") && (w.One("loading_method") != "custom" || Spot(body, cargo) != null));
    }

    /// <summary>The trailers you can own, of one series ("scs.lowloader").</summary>
    private List<Parts> Owned(string series, string only = "")
    {
        var all = new List<Parts>();
        string root = $"/def/vehicle/trailer_owned/{series}/configurations";
        var list = Dir(root);
        // Each arrangement of axles has its own file: no need to read the others.
        if (list.Any(f => File(f).StartsWith(only + "."))) list = list.Where(f => File(f).StartsWith(only + ".")).ToList();
        foreach (string file in list)
            foreach (var config in Text(file).Where(u => u.Type == "trailer_configuration"))
            {
                var chassis = config.All("chassis[]").ToList();
                string folder = root + "/" + config.Name.TrimStart('.');
                foreach (var set in Dir(folder).SelectMany(Text).Where(u => u.Type == "trailer_body_set"))
                {
                    var bodies = set.All("body[]").ToList();
                    string definition = Plain(set.One("trailer_definition") ?? "", "trailer_def.");
                    for (int i = 0; i < chassis.Count; i++)
                        all.Add(new(series, definition, chassis[i], i < bodies.Count && bodies[i] != "" ? bodies[i] : null, i, chassis.Count));
                }
            }
        return all;
    }

    /// <summary>The trailers of the companies and of special transports.</summary>
    private List<Parts> Company()
    {
        if (company != null) return company;
        company = new();
        foreach (string file in Dir("/def/vehicle/trailer", ".sui"))
        {
            if (file.Contains("traffic") || file.Contains("parked")) continue;
            var units = Text(file);
            foreach (var first in units.Where(u => u.Type == "trailer" && !u.Name.StartsWith('.')))
            {
                var chain = new List<Unit> { first };
                while (chain[^1].One("slave_trailer") is { } next && chain.Count < 6 && units.FirstOrDefault(u => u.Type == "trailer" && u.Name == next) is { } unit) chain.Add(unit);
                for (int i = 0; i < chain.Count; i++)
                {
                    string? chassis = null, body = null;
                    foreach (string part in chain[i].All("accessories[]"))
                    {
                        string? path = units.FirstOrDefault(u => u.Name == part)?.One("data_path");
                        if (path == null) continue;
                        if (part.EndsWith("chassis")) chassis = path;
                        else if (part.EndsWith("body")) body = path;
                    }
                    if (chassis != null) company.Add(new(Plain(first.Name, "trailer."), Plain(first.One("trailer_definition") ?? "", "trailer_def."), chassis, body, i, chain.Count));
                }
            }
        }
        return company;
    }

    // ---- how big ----

    private (Extent Trailer, Extent Load, bool Meant) Together(Parts p, string cargo, TrailerKey trailer)
    {
        var chassis = Part(p.Chassis);
        if (chassis == null) return (Extent.None, Extent.None, false);
        var size = chassis.Solid;
        var body = p.Body != null ? Part(p.Body) : null;
        Vector3 at = chassis.Spots.GetValueOrDefault("body");
        if (body != null) size = size.With(body.Solid.Moved(at, Quaternion.Identity));
        var spots = new Dictionary<string, Vector3>(chassis.Spots);
        if (body != null) foreach (var (name, spot) in body.Spots) spots[name] = spot + at;
        var def = p.Body != null ? Text(p.Body).FirstOrDefault(u => u.Type == "accessory_trailer_body_data") : null;
        if (cargo == "") return (size, Extent.None, true);
        var (load, meant) = Load(cargo, Plain(trailer.Accessory), def, spots, null);
        return (size, load, meant);
    }

    /// <summary>The ways a cargo can stand on a trailer.</summary>
    private IEnumerable<Unit> Ways(string cargo) => Dir("/def/vehicle/cargo/" + cargo).SelectMany(Text).Where(u => u.Type == "cargo_model_match");

    /// <summary>Its exact place on a low loader, if it has one.</summary>
    private (Vector3 At, Quaternion Turn)? Spot(Unit body, string cargo)
    {
        if (body.One("cargo_custom_loads_path") is not { } path) return null;
        var load = Dir(path).SelectMany(Text).FirstOrDefault(u => u.One("cargo_token") == cargo);
        if (load == null) return null;
        Vector3 turn = Vector(load.One("rotation")) * (MathF.PI / 180f);
        return (Vector(load.One("offset")), Quaternion.CreateFromYawPitchRoll(turn.Y, turn.X, turn.Z));
    }

    /// <summary>Where the load is, in the trailer's coordinates. None when it is out of sight inside the trailer. Meant: the files give it a place there.</summary>
    private (Extent Size, bool Meant) Load(string cargo, string accessory, Unit? body, Dictionary<string, Vector3>? spots, LoadBox? usual)
    {
        if (cargo == "") return (Extent.None, true);
        var methods = body?.All("cargo_loading_methods[]").ToList() ?? new();
        if (usual == null && methods.Count == 0) return (Extent.None, true); // closed: a box, a tank, a dolly
        var ways = Ways(cargo).ToList();
        bool meant = true;
        if (methods.Count > 0 && ways.Count > 0 && !ways.Any(w => methods.Contains(w.One("loading_method") ?? "")))
            return (Extent.None, false); // no way to stand on this trailer: showing it anyway made box trailers "oversize"
        if (methods.Count > 0) ways = ways.Where(w => methods.Contains(w.One("loading_method") ?? "")).ToList();
        ways = ways.Where(w => w.One("loading_method") != "auxiliary_only").ToList();
        var exact = body != null && ways.Any(w => w.One("loading_method") == "custom") ? Spot(body, cargo) : null;
        if (exact == null && methods.Count > 0 && ways.Count > 0 && ways.All(w => w.One("loading_method") == "custom")) meant = false;
        if (exact != null) ways = ways.Where(w => w.One("loading_method") == "custom").ToList();

        // Loading areas: a container trailer can have two, a low bed has a short one on its neck.
        var areas = new List<(Vector3 From, Vector3 To)>();
        for (int i = 0; spots != null && spots.TryGetValue("larea_s_" + i, out var a) && spots.TryGetValue("larea_e_" + i, out var b); i++) areas.Add((a, b));
        float Room((Vector3 From, Vector3 To) area) => area.To.Z - area.From.Z;
        float most = areas.Count == 0 ? 0f : areas.Max(Room);

        var all = Extent.None;
        foreach (var way in ways)
        {
            bool inAreas = areas.Count > 0 && way.One("loading_method") != "custom";
            var things = way.All("data_path[]").SelectMany(d => Text(d).Where(u => u.Type is "accessory_cargo_data" or "dynamic_cargo_data").Select(u => (Path: d, Unit: u))).ToList();
            // Telemetry may name the very thing on the trailer.
            if (accessory != "" && things.Any(t => Plain(t.Unit.Name) == accessory)) things = things.Where(t => Plain(t.Unit.Name) == accessory).ToList();
            var sizes = things.Select(t => Part(t.Path, true)?.Solid ?? Extent.None).Where(s => !s.Empty).ToList();
            // The same goods come in several lengths (beams, containers): the game takes one that fits.
            if (inAreas && sizes.Any(s => s.Size.Z < most + 0.3f)) sizes = sizes.Where(s => s.Size.Z < most + 0.3f).ToList();
            foreach (var size in sizes)
            {
                if (spots == null)
                {
                    all = all.With(size.Moved(new(0f, 1.2f, usual == null ? 0f : -(usual.Front + usual.Rear) / 2f - (size.Min.Z + size.Max.Z) / 2f), Quaternion.Identity));
                    continue;
                }
                var spot = spots.GetValueOrDefault("cargo");
                if (exact is { } e) { all = all.With(size.Moved(spot + e.At, e.Turn)); continue; }
                if (!inAreas) { all = all.With(size.Moved(spot, Quaternion.Identity)); continue; }
                // In the middle of each area it is not too long for. Small goods stand in rows between the edges.
                foreach (var area in areas.Where(a => Room(a) > MathF.Min(most, size.Size.Z) - 0.05f))
                    all = all.With(size.Moved(new((area.From.X + area.To.X) / 2f, area.From.Y, (area.From.Z + area.To.Z) / 2f - (size.Min.Z + size.Max.Z) / 2f), Quaternion.Identity));
            }
        }
        return (all, meant);
    }

    /// <summary>
    ///  The model a definition file names. Its solid size is what the game collides with; a load also counts with what can be
    ///  seen of it, because a big load's collision shape is sometimes smaller than the load.
    /// </summary>
    private Shell? Part(string definition, bool load = false)
    {
        if (shells.TryGetValue(definition, out var known)) return known;
        Shell? shell = null;
        try
        {
            var unit = Text(definition).FirstOrDefault(u => u.One("model") != null || u.One("detail_model") != null || u.One("collision") != null);
            if (unit != null)
            {
                string variant = unit.One("variant") ?? "default";
                Extent? solid = unit.One("collision") is { } hull && files.FileExists(hull) ? Hull.Read(files.ReadAllBytes(hull), variant) : null;
                string? path = new[] { unit.One("detail_model"), unit.One("model") }.FirstOrDefault(m => m != null && files.FileExists(m));
                var spots = new Dictionary<string, Vector3>();
                if (path != null)
                {
                    var model = TruckLib.Models.Model.Load(files.ReadAllBytes(path), files.ReadAllBytes(Regex.Replace(path, "\\.pmd$", ".pmg")));
                    // One model can be several trailers, each with its own loading areas: those of the other variants do not count.
                    var shown = Shown(model, variant);
                    foreach (var part in shown)
                        foreach (var spot in part.Locators) spots.TryAdd(spot.Name.ToString(), spot.Position);
                    foreach (var spot in model.Parts.Except(shown).SelectMany(p => p.Locators))
                        if (spot.Name.ToString() is var name && !name.StartsWith("larea") && name != "cargo") spots.TryAdd(name, spot.Position);
                    if (load || solid == null) solid = (solid ?? Extent.None).With(Seen(model, variant));
                }
                if (solid != null) shell = new(solid.Value, spots);
            }
        }
        catch (Exception e) { Problem($"{definition}: {e.Message}"); }
        return shells[definition] = shell;
    }

    /// <summary>The size of the visible model, without the painted shadow around it.</summary>
    private Extent Seen(TruckLib.Models.Model model, string variant)
    {
        var all = Extent.None;
        foreach (var piece in Shown(model, variant).SelectMany(p => p.Pieces))
        {
            if (model.Looks.Count > 0 && piece.Material < model.Looks[0].Materials.Count && Shadow(model.Looks[0].Materials[(int)piece.Material])) continue;
            foreach (var corner in piece.Vertices) all = all.With(corner.Position);
        }
        return all;
    }

    /// <summary>The parts of a model that belong to one variant.</summary>
    private static List<TruckLib.Models.Part> Shown(TruckLib.Models.Model model, string variant)
    {
        int v = Math.Max(0, model.Variants.FindIndex(x => x.Name.ToString() == variant));
        var shows = v < model.Variants.Count ? model.Variants[v].Attributes : null;
        return model.Parts.Where((_, p) => shows == null || p >= shows.Count || shows[p].Tag.ToString() != "visible" || shows[p].Value != 0).ToList();
    }

    private readonly Dictionary<string, bool> shadows = new();

    private bool Shadow(string material)
    {
        if (shadows.TryGetValue(material, out bool is_)) return is_;
        try { is_ = files.FileExists(material) && files.ReadAllText(material).Contains("fakeshadow"); } catch (Exception) { }
        return shadows[material] = is_;
    }

    // ---- reading ----

    private static string File(string path) => path[(path.LastIndexOf('/') + 1)..];

    private List<string> Dir(string path, string ending = ".sii")
    {
        try
        {
            if (!files.DirectoryExists(path)) return new();
            return files.GetFiles(path).Where(f => f.EndsWith(ending)).Select(f => f.StartsWith('/') ? f : path + "/" + f).OrderBy(f => f, StringComparer.Ordinal).ToList();
        }
        catch (Exception e) { Problem($"{path}: {e.Message}"); return new(); }
    }

    private static readonly Regex head = new(@"^\s*(\w+)\s*:\s*([\w.]+)\s*(\{.*)?$", RegexOptions.Compiled);
    private static readonly Regex value = new(@"^\s*(\w+(?:\[\d*\])?)\s*:\s*(.*?)\s*$", RegexOptions.Compiled);

    private List<Unit> Text(string path)
    {
        if (texts.TryGetValue(path, out var units)) return units;
        units = new();
        try { if (files.FileExists(path)) units = Parse(files.ReadAllText(path)); else Problem("missing " + path); }
        catch (Exception e) { Problem($"{path}: {e.Message}"); }
        return texts[path] = units;
    }

    /// <summary>The blocks of a definition file: type, name, and key: value lines.</summary>
    private static List<Unit> Parse(string text)
    {
        var units = new List<Unit>();
        Unit? next = null, open = null;
        foreach (string raw in text.Split('\n'))
        {
            string line = Uncomment(raw).Trim();
            if (line == "") continue;
            if (open == null)
            {
                var h = head.Match(line);
                if (h.Success) { next = new(h.Groups[1].Value, h.Groups[2].Value, new()); if (h.Groups[3].Success) units.Add(open = next); }
                else if (line[0] == '{' && next != null) { units.Add(open = next); next = null; }
                continue;
            }
            if (line[0] == '}') { open = null; next = null; continue; }
            var m = value.Match(line);
            if (m.Success) open.Values.Add((Regex.Replace(m.Groups[1].Value, @"\[\d+\]", "[]"), m.Groups[2].Value.Trim('"')));
        }
        return units;
    }

    private static string Uncomment(string line)
    {
        bool quoted = false;
        for (int i = 0; i < line.Length; i++)
        {
            if (line[i] == '"') quoted = !quoted;
            else if (!quoted && (line[i] == '#' || line[i] == '/' && i + 1 < line.Length && line[i + 1] == '/')) return line[..i];
        }
        return line;
    }

    private static Vector3 Vector(string? text)
    {
        var n = (text ?? "").Trim('(', ')', ' ').Split(',').Select(s => float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out float f) ? f : 0f).ToArray();
        return n.Length >= 3 ? new(n[0], n[1], n[2]) : Vector3.Zero;
    }
}
