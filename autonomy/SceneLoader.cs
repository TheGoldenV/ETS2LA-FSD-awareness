using System.Numerics;
using System.Text.RegularExpressions;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace Autonomy;

/// <summary>A collision shape in its model's own coordinates: three corners per triangle.</summary>
public sealed record Shape(Vector3[] Corners);

/// <summary>One solid object of the map, standing in its place.</summary>
/// <param name="Kind">What sort of map item: prefab, model, sign, curve, buildings, railing.</param>
/// <param name="File">Its model file: for the log, and to find out what a truck ran into.</param>
/// <param name="Loose">The game lets you push it over (cones, posts, light signs): never part of the obstacle field.</param>
public sealed record Solid(string Kind, string File, ulong Uid, Vector3 At, bool Loose, Column[] Columns, Vector2 Min, Vector2 Max)
{
    /// <summary>Does it reach into a circle?</summary>
    public bool Within(Vector2 at, float radius) => Vector2.DistanceSquared(Vector2.Clamp(at, Min, Max), at) <= radius * radius;
}

/// <summary>
///  Reads the solid objects around a place out of the game's own files: map sector, model, collision part. The first look
///  at an area takes parts of a second, so it is used from a background thread only (and from one thread at a time).
/// </summary>
public sealed class SceneLoader
{
    public const float SectorSize = 4000f;

    /// <summary>A map item that may be solid. Its columns are worked out when the truck first comes near, then kept.</summary>
    private sealed class Candidate(string kind, Vector2 min, Vector2 max, Func<Solid?> make)
    {
        public readonly Vector2 Min = min, Max = max;
        private bool made;
        private Solid? solid;

        public Solid? Get(Action<string> problem)
        {
            if (made) return solid;
            made = true;
            try { solid = make(); }
            catch (Exception e) { problem($"{kind}: {e.Message}"); }
            return solid;
        }

        /// <summary>Gives the columns back; they are worked out again if the truck returns.</summary>
        public void Drop() => (made, solid) = (false, null);
    }

    private sealed record Area(List<MapItem> Items, List<Candidate> Candidates);

    /// <summary>What a definition file says about one sign: its model, its collision file, and whether it can be knocked over.</summary>
    private sealed record SignModel(string Pmd, string? Pmc, bool Loose);

    /// <summary>One way a curve model can be built: the parts repeated along it (with their share of chance).</summary>
    private sealed record Variation(string Name, List<(string[] Parts, float Weight)> Centres);

    /// <param name="Step">Above 0: single things (posts, lamps, masts) this many metres apart, not parts end to end.</param>
    /// <param name="Rigid">Its parts are moved apart to fill the line but not stretched themselves.</param>
    private sealed record CurveModel(string Pmd, List<Variation> Variations, float Step, bool Rigid);

    /// <summary>One part of a model: its collision triangles, and the stretch of the line it takes up.</summary>
    private sealed record Piece(Vector3[] Solid, float From, float To)
    {
        public float Length => To - From;
    }

    private readonly IFileSystem files;
    private readonly string map;
    private readonly Dictionary<string, string> modelFiles = new(), prefabFiles = new(), cornerFiles = new(), railingFiles = new(), buildingFiles = new();
    private readonly Dictionary<string, SignModel> signFiles = new();
    private readonly Dictionary<string, CurveModel> curveModels = new();
    private readonly Dictionary<string, float> roadOffsets = new();
    private readonly Dictionary<string, List<string>> schemes = new();
    private readonly Dictionary<string, Shape?> shapes = new();
    private readonly Dictionary<string, Dictionary<string, Piece>> pieces = new();
    private readonly Dictionary<string, TruckLib.Models.Model?> models = new();
    private readonly Dictionary<string, PrefabDescriptor?> descriptors = new();
    private readonly Dictionary<(int, int), Area> areas = new();

    /// <summary>What went wrong while reading, for the log (first few only).</summary>
    public List<string> Problems { get; } = new();

    /// <param name="map">The map's folder name: "europe" or "usa".</param>
    public SceneLoader(IFileSystem files, string map = "europe")
    {
        this.files = files;
        this.map = map;
        foreach (string file in files.GetFiles("/def/world"))
        {
            string name = file[(file.LastIndexOf('/') + 1)..], kind = name[..Math.Max(name.IndexOf('.'), 0)];
            string path = file.StartsWith('/') ? file : "/def/world/" + file;
            try
            {
                if (kind is "model" or "prefab" or "prefab_corner" or "railing" or "building_model" or "building_scheme" or "sign" or "curve_model" or "road_look") Read(path, kind);
            }
            catch (Exception e) { Problem($"{name}: {e.Message}"); }
        }
    }

    public (int Models, int Prefabs, int Signs) Known => (modelFiles.Count, prefabFiles.Count, signFiles.Count);

    private void Problem(string text) { if (Problems.Count < 12) Problems.Add(text); }

    // ---- definition files ----

    private void Read(string path, string kind)
    {
        string? token = null;
        int depth = 0;
        var values = new List<(string Key, string Value)>();
        foreach (string raw in files.ReadAllText(path).Split('\n'))
        {
            string line = raw.Trim();
            if (line.Length == 0 || line[0] == '#') continue;
            int colon = line.IndexOf(':');
            if (depth <= 1 && colon > 0 && line[0] != '@')
            {
                // "model_def : model.xyz {": the name after the first dot is what the map refers to.
                string unit = line[(colon + 1)..].Trim().TrimEnd('{').Trim();
                int dot = unit.IndexOf('.');
                token = dot > 0 ? unit[(dot + 1)..] : null;
                values.Clear();
            }
            else if (colon > 0 && token != null)
            {
                string key = line[..colon].Trim(), value = line[(colon + 1)..].Trim();
                int bracket = key.IndexOf('[');
                if (bracket > 0) key = key[..bracket];
                else if (key is "variation" or "models") value = ""; // the count of the list that follows
                if (value.StartsWith('"')) value = value[1..Math.Max(value.IndexOf('"', 1), 1)];
                if (value != "") values.Add((key, value));
            }
            foreach (char c in line)
            {
                if (c == '{') depth++;
                else if (c == '}' && --depth == 1 && token != null) { Keep(kind, token, values); token = null; }
            }
        }
    }

    private void Keep(string kind, string token, List<(string Key, string Value)> values)
    {
        string? One(string key) => values.LastOrDefault(v => v.Key == key).Value;
        string? pmd = One("model_desc");
        switch (kind)
        {
            case "building_scheme": schemes[token] = values.Where(v => v.Key == "models").Select(v => v.Value[(v.Value.IndexOf('.') + 1)..]).ToList(); return;
            case "road_look": roadOffsets[token] = float.TryParse(One("road_offset"), System.Globalization.CultureInfo.InvariantCulture, out float o) ? o : 0f; return;
            case var _ when pmd == null: return;
            case "model": modelFiles[token] = pmd; return;
            case "prefab": prefabFiles[token] = pmd; return;
            case "prefab_corner": cornerFiles[token] = pmd; return;
            case "railing": railingFiles[token] = pmd; return;
            // Real houses (no railing_model) are strewn along the line by a random generator of the game's: not placed here.
            case "building_model": if (One("railing_model") == "true") buildingFiles[token] = pmd; return;
            case "sign": signFiles[token] = new SignModel(pmd, One("model_coll"), One("dynamic") == "true"); return;
            case "curve_model":
                // "name | part : 1.0 | part,part : 0.5"
                curveModels[token] = new CurveModel(pmd, values.Where(v => v.Key == "variation").Select(v =>
                {
                    string[] cut = v.Value.Split('|', StringSplitOptions.TrimEntries);
                    var centres = cut.Skip(1).Select(c => c.Split(':', StringSplitOptions.TrimEntries)).Where(c => c[0] != "")
                        .Select(c => (c[0].Split(',', StringSplitOptions.TrimEntries), c.Length > 1 && float.TryParse(c[1], System.Globalization.CultureInfo.InvariantCulture, out float w) ? w : 1f)).ToList();
                    return new Variation(cut[0], centres);
                }).ToList(), float.TryParse(One("fixed_step"), System.Globalization.CultureInfo.InvariantCulture, out float step) ? step : 0f, One("no_geometry_stretch") == "true");
                return;
        }
    }

    public string? PrefabFile(string token) => prefabFiles.GetValueOrDefault(token);

    // ---- models ----

    private TruckLib.Models.Model? ModelOf(string pmd)
    {
        if (models.TryGetValue(pmd, out var known)) return known;
        TruckLib.Models.Model? model = null;
        try
        {
            string pmg = Regex.Replace(pmd, "\\.pmd$", ".pmg");
            if (files.FileExists(pmd) && files.FileExists(pmg)) model = TruckLib.Models.Model.Load(files.ReadAllBytes(pmd), files.ReadAllBytes(pmg));
        }
        catch (Exception e) { Problem($"{pmd}: {e.Message}"); }
        // Whole models are big; what is needed of them is kept as shapes, so only the last few stay.
        if (models.Count >= 8) models.Clear();
        return models[pmd] = model;
    }

    private static IEnumerable<Vector3> Corners(TruckLib.Models.Part part)
    {
        foreach (var piece in part.Pieces)
            foreach (var t in piece.Triangles)
            {
                yield return piece.Vertices[t.A].Position;
                yield return piece.Vertices[t.B].Position;
                yield return piece.Vertices[t.C].Position;
            }
    }

    /// <summary>Parts called coll... or _col... are what the game's physics meet; everything else is only to look at.</summary>
    private static bool Collides(string part) => part.StartsWith("coll") || part.StartsWith("_col") || part.Contains("_coll");

    /// <summary>The solid part of a model file, null if it has none.</summary>
    /// <param name="extra">Optional parts the map switches on for this one object (a fence, a second pillar).</param>
    public Shape? ShapeOf(string pmd, string variant, IReadOnlyList<Token>? extra = null)
    {
        string key = pmd + "|" + variant + (extra is { Count: > 0 } ? "|" + string.Join(",", extra) : "");
        if (shapes.TryGetValue(key, out var known)) return known;
        Shape? shape = null;
        if (ModelOf(pmd) is { } model)
        {
            var on = extra?.Select(t => t.ToString()).ToHashSet() ?? new HashSet<string>();
            int v = Math.Max(0, model.Variants.FindIndex(x => x.Name.ToString() == variant));
            var corners = new List<Vector3>();
            for (int p = 0; p < model.Parts.Count; p++)
            {
                string name = model.Parts[p].Name.ToString();
                if (!Collides(name)) continue;
                // "_colfence" belongs to "_fence" and comes and goes with it.
                if (Shown(model, v, p) || on.Contains(name) || name.StartsWith("_col") && on.Contains("_" + name[4..])) corners.AddRange(Corners(model.Parts[p]));
            }
            if (corners.Count > 0) shape = new Shape(corners.ToArray());
        }
        return shapes[key] = shape;
    }

    // A variant can hide parts: "visible" 0.
    private static bool Shown(TruckLib.Models.Model model, int variant, int part)
    {
        if (variant >= model.Variants.Count) return true;
        var parts = model.Variants[variant].Attributes;
        if (part >= parts.Count) return true;
        var a = parts[part];
        return a.Tag.ToString() != "visible" || a.Value != 0;
    }

    public PrefabDescriptor? Descriptor(string prefabToken)
    {
        if (descriptors.TryGetValue(prefabToken, out var known)) return known;
        PrefabDescriptor? d = null;
        try
        {
            if (prefabFiles.TryGetValue(prefabToken, out var pmd))
            {
                string ppd = Regex.Replace(pmd, "\\.pmd$", ".ppd");
                if (files.FileExists(ppd)) d = PrefabDescriptor.Load(files.ReadAllBytes(ppd));
            }
        }
        catch (Exception e) { Problem($"{prefabToken}: {e.Message}"); }
        return descriptors[prefabToken] = d;
    }

    // ---- the map ----

    /// <summary>The map items of one 4 km sector (kept once read).</summary>
    public List<MapItem> Sector(int x, int z) => AreaOf(x, z).Items;

    private Area AreaOf(int x, int z)
    {
        if (areas.TryGetValue((x, z), out var known)) return known;
        var items = new List<MapItem>();
        string N(int v) => (v < 0 ? "-" : "+") + Math.Abs(v).ToString("0000");
        try
        {
            if (files.FileExists($"/map/{map}/sec{N(x)}{N(z)}.base"))
                items.AddRange(Map.Open($"/map/{map}.mbd", files, new[] { new SectorCoordinate(x, z) }).MapItems.Values);
        }
        catch (Exception e) { Problem($"sector {x},{z}: {e.Message}"); }
        var candidates = new List<Candidate>();
        foreach (var item in items) Consider(item, candidates);
        return areas[(x, z)] = new Area(items, candidates);
    }

    /// <summary>
    ///  Drops sectors that are far away, and the finished columns of objects more than 1200 m away (they are what fills the
    ///  memory: a motorway sector has several hundred MB of them). Call it before each new look around.
    /// </summary>
    /// <param name="beyond">Metres to the middle of a 4 km sector; below about 3500 the next sector would go as well.</param>
    public void Forget(Vector2 at, float beyond = 9000f)
    {
        foreach (var key in areas.Keys.ToList())
            if (Vector2.Distance(new((key.Item1 + 0.5f) * SectorSize, (key.Item2 + 0.5f) * SectorSize), at) > beyond) areas.Remove(key);
            else foreach (var c in areas[key].Candidates)
                if (Vector2.DistanceSquared(Vector2.Clamp(at, c.Min, c.Max), at) > 1200f * 1200f) c.Drop();
        // Shapes are small and shared by many objects, but a drive across the continent must not collect them for ever.
        if (shapes.Count > 4000) shapes.Clear();
        if (pieces.Count > 800) pieces.Clear();
        if (descriptors.Count > 600) descriptors.Clear();
    }

    private static IEnumerable<(int X, int Z)> SectorsAround(Vector2 at, float radius)
    {
        int S(float v) => (int)MathF.Floor(v / SectorSize);
        for (int x = S(at.X - radius); x <= S(at.X + radius); x++)
            for (int z = S(at.Y - radius); z <= S(at.Y + radius); z++) yield return (x, z);
    }

    /// <summary>All map items whose sectors touch a circle.</summary>
    public IEnumerable<MapItem> Around(Vector2 at, float radius)
    {
        foreach (var (x, z) in SectorsAround(at, radius))
            foreach (var item in Sector(x, z)) yield return item;
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);

    /// <summary>Every solid object that reaches into a circle, the loose ones too.</summary>
    public IEnumerable<Solid> Solids(Vector2 at, float radius)
    {
        // An object belongs to the sector its first node lies in, but may reach into the next one.
        foreach (var (x, z) in SectorsAround(at, radius + 150f))
            foreach (var c in AreaOf(x, z).Candidates)
            {
                if (Vector2.DistanceSquared(Vector2.Clamp(at, c.Min, c.Max), at) > radius * radius) continue;
                if (c.Get(Problem) is { } solid && solid.Within(at, radius)) yield return solid;
            }
    }

    /// <summary>Adds every solid object within radius to the builder. Returns how many objects.</summary>
    public int Collect(Vector2 at, float radius, ObstacleBuilder into, Action<string, Vector3>? tell = null)
    {
        int objects = 0;
        foreach (var solid in Solids(at, radius))
        {
            if (solid.Loose) continue;
            objects++;
            tell?.Invoke(solid.Kind + " " + solid.File, solid.At);
            into.Add(solid.Columns);
        }
        return objects;
    }

    private static Solid? Finish(string kind, string file, ulong uid, Vector3 at, bool loose, Vector3[] world)
    {
        var columns = ObstacleBuilder.Columns(world);
        if (columns.Length == 0) return null;
        Vector2 min = new(float.MaxValue), max = new(float.MinValue);
        foreach (var c in columns)
        {
            var p = new Vector2(c.X, c.Z);
            min = Vector2.Min(min, p); max = Vector2.Max(max, p);
        }
        return new Solid(kind, file, uid, at, loose, columns, min, max);
    }

    private static Vector3[] Move(Vector3[] corners, Func<Vector3, Vector3> place)
    {
        var world = new Vector3[corners.Length];
        for (int i = 0; i < corners.Length; i++) world[i] = place(corners[i]);
        return world;
    }

    /// <summary>Notes a map item that may be solid, with a rough box around it: how far a model reaches is only known once it is read.</summary>
    private void Consider(MapItem item, List<Candidate> into)
    {
        void Note(string kind, IEnumerable<Vector3> spots, float reach, Func<Solid?> make)
        {
            Vector2 min = new(float.MaxValue), max = new(float.MinValue);
            foreach (var s in spots) { min = Vector2.Min(min, Flat(s)); max = Vector2.Max(max, Flat(s)); }
            into.Add(new Candidate(kind, min - new Vector2(reach), max + new Vector2(reach), make));
        }

        switch (item)
        {
            case Compound c when c.Collision:
                foreach (var part in c.MapItems.Values) Consider(part, into);
                break;
            case Prefab p when p.Collision && p.Nodes.Count > 0 && prefabFiles.TryGetValue(p.Model.ToString(), out var pmd):
                Note("prefab", p.Nodes.Select(n => n.Position), 120f, () =>
                    Descriptor(p.Model.ToString()) is { } d && Place(p, d) is { } place && ShapeOf(pmd, p.Variant.ToString(), p.AdditionalParts) is { } shape
                        ? Finish("prefab", pmd, p.Uid, p.Nodes[0].Position, false, Move(shape.Corners, place)) : null);
                break;
            case TruckLib.ScsMap.Model m when m.Collision && m.Node != null && modelFiles.TryGetValue(m.Name.ToString(), out var pmd):
                Note("model", new[] { m.Node.Position }, 120f, () =>
                {
                    if (ShapeOf(pmd, m.Variant.ToString(), m.AdditionalParts) is not { } shape) return null;
                    Vector3 pos = m.Node.Position, scale = m.Scale;
                    Quaternion turn = m.Node.Rotation;
                    return Finish("model", pmd, m.Uid, pos, false, Move(shape.Corners, v => pos + Vector3.Transform(v * scale, turn)));
                });
                break;
            case TruckLib.ScsMap.Sign s when s.Collision && s.Node != null && signFiles.TryGetValue(s.Model.ToString(), out var sign):
                Note("sign", new[] { s.Node.Position }, 60f, () =>
                {
                    if ((sign.Pmc != null ? CollisionFile(sign.Pmc, s.Variant.ToString()) : ShapeOf(sign.Pmd, s.Variant.ToString())) is not { } shape) return null;
                    Vector3 pos = s.Node.Position;
                    Quaternion turn = s.Node.Rotation;
                    return Finish("sign", sign.Pmd, s.Uid, pos, sign.Loose, Move(shape.Corners, v => pos + Vector3.Transform(v, turn)));
                });
                break;
            case Curve c when c.Collision && c.Node != null && c.ForwardNode != null:
                foreach (var sub in c.Subcurves)
                    if (sub != null && curveModels.TryGetValue(sub.Model.ToString(), out var curve))
                        Note("curve", new[] { c.Node.Position, c.ForwardNode.Position }, c.Length / 2f + 20f, () => Build(c, sub, curve));
                break;
            case Buildings b when b.Collision && b.Node != null && b.ForwardNode != null && schemes.TryGetValue(b.Name.ToString(), out var scheme):
                if (scheme.Select(m => buildingFiles.GetValueOrDefault(m)).FirstOrDefault(f => f != null) is { } wall)
                    Note("buildings", new[] { b.Node.Position, b.ForwardNode.Position }, b.Length / 2f + 20f, () => Build(b, wall));
                break;
            case Road r when r.Collision && r.Node != null && r.ForwardNode != null && roadOffsets.TryGetValue(r.RoadType.ToString(), out float inner):
                foreach (var (side, right) in new[] { (r.Left, false), (r.Right, true) })
                    foreach (var rail in side.Railings.Models)
                        if (railingFiles.TryGetValue(rail.Model.ToString(), out var pmd))
                            Note("railing", new[] { r.Node.Position, r.ForwardNode.Position }, r.Length / 2f + 40f, () => Build(r, side, right, pmd, inner + rail.Offset));
                break;
        }
    }

    // ---- signs: their physics are in a file of their own ----

    /// <summary>The solid shapes in a .pmc file: boxes, cylinders and convex lumps, each hung at its own spot of the model.</summary>
    private Shape? CollisionFile(string pmc, string variant)
    {
        string key = pmc + "|" + variant;
        if (shapes.TryGetValue(key, out var known)) return known;
        Shape? shape = null;
        try
        {
            if (files.FileExists(pmc) && CollisionShapes.Read(files.ReadAllBytes(pmc), new Token(variant).Value) is { Length: > 0 } corners) shape = new Shape(corners);
        }
        catch (Exception e) { Problem($"{pmc}: {e.Message}"); }
        return shapes[key] = shape;
    }

    // ---- fences, barriers and walls: one model repeated along a line ----

    /// <summary>The parts of a model that is repeated along a line, by the name of the part you see.</summary>
    private Dictionary<string, Piece> Pieces(string pmd)
    {
        if (pieces.TryGetValue(pmd, out var known)) return known;
        var all = new Dictionary<string, Piece>();
        if (ModelOf(pmd) is { } model)
        {
            var parts = new Dictionary<string, TruckLib.Models.Part>();
            foreach (var p in model.Parts) parts.TryAdd(p.Name.ToString(), p);
            foreach (var (name, part) in parts)
            {
                // "vca" is solid as "vca_c"; "center15m" as "centercol15m" or "center_coll". Without such a partner a part is
                // only there to be looked at (a row of trees).
                string col = Regex.Replace(name, @"^([a-z_]+?)(\d+m)?$", "$1col$2");
                var solid = parts.GetValueOrDefault(name + "_c") ?? parts.GetValueOrDefault(name + "_coll") ?? (col != name ? parts.GetValueOrDefault(col) : null);
                float from = float.MaxValue, to = float.MinValue;
                foreach (var v in part.Pieces.SelectMany(p => p.Vertices)) { from = MathF.Min(from, v.Position.Z); to = MathF.Max(to, v.Position.Z); }
                if (to - from > 0.01f) all[name] = new Piece(solid == null ? Array.Empty<Vector3>() : Corners(solid).ToArray(), from, to);
            }
        }
        return pieces[pmd] = all;
    }

    private Solid? Build(Curve c, Subcurve sub, CurveModel curve)
    {
        var parts = Pieces(curve.Pmd);
        var variation = curve.Variations.FirstOrDefault(v => v.Name == sub.CenterPartVariation.ToString());
        // Where the game throws dice between similar parts, take the likeliest: they differ in looks far more than in shape.
        string[] names = variation?.Centres.OrderByDescending(p => p.Weight).Select(p => p.Parts).FirstOrDefault(p => p.Any(n => parts.ContainsKey(n))) ?? Array.Empty<string>();
        var centre = names.Where(parts.ContainsKey).Select(n => parts[n]).ToList();
        Piece? first = parts.GetValueOrDefault(sub.FirstPart.ToString()), last = parts.GetValueOrDefault(sub.LastPart.ToString());
        if (centre.All(p => p.Solid.Length == 0) && first is not { Solid.Length: > 0 } && last is not { Solid.Length: > 0 }) return null;

        var line = new Line(c, c.UseLinearPath, sub.IgnoreHeightOffsets ? null : sub.HeightOffsets, sub.InitialHeightOffset);
        float scale = sub.Scale > 0.01f ? sub.Scale : 1f, stretch = sub.Stretch > 0.01f ? sub.Stretch : 1f, side = sub.InvertGeometry ? -1f : 1f;
        Vector2 Across(Vector3 v, float s)
        {
            float t = Math.Clamp(s / line.Length, 0f, 1f);
            return new Vector2(-v.X * scale * side + sub.OffsetFromBaseCurveStartX + (sub.OffsetFromBaseCurveEndX - sub.OffsetFromBaseCurveStartX) * t,
                v.Y * scale + sub.OffsetFromBaseCurveStartY + (sub.OffsetFromBaseCurveEndY - sub.OffsetFromBaseCurveStartY) * t);
        }
        float step = (sub.FixedStep > 0 ? sub.FixedStep : curve.Step) * stretch;
        var world = step > 0.1f ? Spaced(line, first, centre, last, step, scale, Across)
            : Along(line, first, centre, last, scale, stretch * scale, curve.Rigid ? scale : 0f, Across, up: true);
        return Finish("curve", curve.Pmd, c.Uid, c.Node.Position, false, world);
    }

    private Solid? Build(Buildings b, string pmd)
    {
        var parts = Pieces(pmd);
        // Road railings come in two lengths; the long one is for lines that have room for it.
        string size = parts.ContainsKey("center") ? "" : b.Length >= 15f ? "15m" : "5m";
        if (parts.GetValueOrDefault("center" + size) is not { } centre) return null;
        Piece? first = parts.GetValueOrDefault("start" + size), last = parts.GetValueOrDefault("end" + size);
        if (centre.Solid.Length == 0 && first is not { Solid.Length: > 0 } && last is not { Solid.Length: > 0 }) return null;
        var line = new Line(b, false, b.HeightOffsets, 0f);
        var world = Along(line, first, new List<Piece> { centre }, last, 1f, b.Stretch > 0.01f ? b.Stretch : 1f, 0f, (v, _) => new Vector2(-v.X, v.Y));
        return Finish("buildings", pmd, b.Uid, b.Node.Position, false, world);
    }

    /// <summary>
    ///  A railing beside a road. Its place is given in metres outwards from where the lanes of its side begin, and its
    ///  model's +X points outwards too: on the right side it therefore runs against the road's direction.
    /// </summary>
    private Solid? Build(Road r, RoadSide side, bool right, string pmd, float outwards)
    {
        var parts = Pieces(pmd);
        // Only the centre parts: a railing goes on from one road item to the next, and which of them ends is not said here.
        if ((parts.GetValueOrDefault("center15m") ?? parts.GetValueOrDefault("center5m") ?? parts.GetValueOrDefault("center")) is not { Solid.Length: > 0 } centre) return null;
        var line = new Line(r, false, null, side.HeightOffset);
        var row = new List<Piece> { centre };
        Vector3[] Lay(bool inverted) => Along(line, null, row, null, 1f, 1f, 0f, (v, _) =>
        {
            float x = outwards + (inverted ? -v.X : v.X);
            return new Vector2(right ? x : -x, v.Y);
        });
        var world = Lay(side.Railings.InvertRailing);
        if (side.Railings.DoubleSided) world = world.Concat(Lay(!side.Railings.InvertRailing)).ToArray();
        return Finish("railing", pmd, r.Uid, r.Node.Position, false, world);
    }

    /// <summary>
    ///  Lays a first part, as many centre parts as fit, and a last part end to end along a line, all stretched a little so
    ///  that they fill it exactly. A model runs along the line towards its own +Z, so its +X points to the left.
    /// </summary>
    /// <param name="rigid">Above 0: each part keeps this scale and stands in the middle of its share of the line.</param>
    /// <param name="across">Model point and metres along the line to metres right of the line and metres up.</param>
    /// <param name="up">
    ///  A part more rather than a part less: so the game does with curves, but not with buildings. The posts of a border's
    ///  canopy stood 1.5 m off, in the lane instead of on the kerb, until 23 Dec. A photo of them and the height lists of 8280
    ///  curves on the map settle it: where the two ways differ, 3269 fit this one and 1245 the other.
    /// </param>
    private static Vector3[] Along(Line line, Piece? first, List<Piece> centre, Piece? last, float endScale, float centreScale, float rigid, Func<Vector3, float, Vector2> across, bool up = false)
    {
        float ends = ((first?.Length ?? 0f) + (last?.Length ?? 0f)) * endScale, round = centre.Sum(p => p.Length) * centreScale;
        var row = new List<(Piece Piece, float Length)>();
        if (first != null) row.Add((first, first.Length * endScale));
        if (centre.Count > 0 && round > 0.05f)
        {
            float left = line.Length - ends;
            // Whole parts only: count them one by one, as a pattern of several may stop half way.
            float one = round / centre.Count;
            int n = Math.Clamp((int)(up ? MathF.Ceiling(left / one - 0.001f) : MathF.Round(left / one)), row.Count == 0 && last == null ? 1 : 0, 4000);
            for (int i = 0; i < n; i++) row.Add((centre[i % centre.Count], centre[i % centre.Count].Length * centreScale));
        }
        if (last != null) row.Add((last, last.Length * endScale));
        float total = row.Sum(r => r.Length), fit = total > 0.05f ? line.Length / total : 1f, at = 0f;
        line.Parts = Math.Max(row.Count, 1);
        var world = new List<Vector3>();
        foreach (var (piece, length) in row)
        {
            float metres = rigid > 0f ? rigid : length * fit / piece.Length, gap = (length * fit - piece.Length * metres) / 2f;
            foreach (var v in piece.Solid)
            {
                float s = at + gap + (v.Z - piece.From) * metres;
                Vector2 off = across(v, s);
                world.Add(line.At(s, off.X, off.Y));
            }
            at += length * fit;
        }
        return world.ToArray();
    }

    /// <summary>
    ///  Stands single things along a line. The game takes as many steps as are needed to keep them no further apart than
    ///  the step, so there is one thing more than there are steps (the map's own height lists show it).
    /// </summary>
    private static Vector3[] Spaced(Line line, Piece? first, List<Piece> centre, Piece? last, float step, float scale, Func<Vector3, float, Vector2> across)
    {
        int n = Math.Clamp((int)MathF.Ceiling(line.Length / step), 1, 2000);
        line.Parts = n;
        var world = new List<Vector3>();
        for (int i = 0; i <= n; i++)
        {
            var piece = i == 0 ? first : i == n ? last : centre.Count > 0 ? centre[(i - 1) % centre.Count] : null;
            if (piece == null) continue;
            float at = line.Length * i / n, middle = (piece.From + piece.To) / 2f;
            foreach (var v in piece.Solid)
            {
                float s = at + (v.Z - middle) * scale;
                Vector2 off = across(v, s);
                world.Add(line.At(s, off.X, off.Y));
            }
        }
        return world.ToArray();
    }

    /// <summary>The curved line between two map nodes, measured in metres along it.</summary>
    private sealed class Line
    {
        private readonly Vector3[] points;
        private readonly float[] run;
        private readonly List<float>? heights;
        private readonly float start;

        public float Length => run[^1];

        /// <summary>How many parts are laid along it: the list of heights has one for each.</summary>
        public int Parts { get; set; } = 1;

        public Line(PolylineItem item, bool straight, List<float>? heights, float start)
        {
            int n = straight ? 1 : Math.Clamp((int)(item.Length / 1.5f), 2, 400);
            points = new Vector3[n + 1];
            run = new float[n + 1];
            for (int i = 0; i <= n; i++)
            {
                points[i] = i == 0 ? item.Node.Position : i == n ? item.ForwardNode.Position : item.InterpolateCurve((float)i / n).Position;
                if (i > 0) run[i] = run[i - 1] + Vector3.Distance(points[i], points[i - 1]);
            }
            this.heights = heights is { Count: > 0 } ? heights : null;
            this.start = start;
        }

        /// <summary>The world point s metres along, right metres to the right of the line and up metres above it.</summary>
        public Vector3 At(float s, float right, float up)
        {
            int i = Array.BinarySearch(run, s);
            if (i < 0) i = ~i;
            i = Math.Clamp(i, 1, run.Length - 1);
            float piece = MathF.Max(run[i] - run[i - 1], 1e-4f), t = (s - run[i - 1]) / piece; // beyond an end: straight on
            Vector3 p = points[i - 1] + (points[i] - points[i - 1]) * t;
            // Halfway into a step the line looks along that step; near its ends, half way to the neighbour's direction.
            Vector2 here = Way(i), other = t < 0.5f ? Way(Math.Max(i - 1, 1)) : Way(Math.Min(i + 1, run.Length - 1));
            Vector2 way = Vector2.Normalize(Vector2.Lerp(here, other, Math.Clamp(MathF.Abs(t - 0.5f), 0f, 0.5f)));
            return new Vector3(p.X - way.Y * right, p.Y + up + Rise(s), p.Z + way.X * right);
        }

        private Vector2 Way(int i)
        {
            Vector2 d = Flat(points[i] - points[i - 1]);
            return d.LengthSquared() > 1e-8f ? Vector2.Normalize(d) : new Vector2(0f, -1f);
        }

        // The editor lets a fence follow the ground: one height for the end of each part, in order. The list can be longer
        // than the fence (left over from before it was changed), so it goes by the count of parts, not by the list's length.
        private float Rise(float s)
        {
            if (heights == null) return start;
            float f = Math.Clamp(s / MathF.Max(Length, 0.01f), 0f, 1f) * Parts;
            int i = Math.Min((int)f, Parts - 1);
            if (i >= heights.Count) return heights[^1];
            float a = i == 0 ? start : heights[i - 1];
            return a + (heights[i] - a) * (f - i);
        }
    }

    /// <summary>Where a prefab's own coordinates land in the world.</summary>
    public static Func<Vector3, Vector3>? Place(Prefab prefab, PrefabDescriptor d)
    {
        if (prefab.Nodes.Count == 0 || prefab.Origin >= d.Nodes.Count) return null;
        INode node = prefab.Nodes[0];
        var origin = d.Nodes[prefab.Origin];
        // The node on the map and the prefab's own node are the same thing seen from both sides, slope included: turning by
        // the heading alone leaves the far end of a prefab on a hill up to 4 m too high or too low.
        Vector3 look = Vector3.Normalize(origin.Direction);
        var own = Quaternion.CreateFromYawPitchRoll(MathF.Atan2(-look.X, -look.Z), MathF.Asin(Math.Clamp(look.Y, -1f, 1f)), 0f);
        Quaternion turn = node.Rotation * Quaternion.Inverse(own);
        Vector3 at = node.Position, from = origin.Position;
        return p => at + Vector3.Transform(p - from, turn);
    }

    /// <summary>How far a prefab's other nodes miss their places on the map (metres): a check of Place.</summary>
    public static float Misfit(Prefab prefab, PrefabDescriptor d)
    {
        var place = Place(prefab, d);
        if (place == null) return float.MaxValue;
        float worst = 0f;
        for (int i = 0; i < prefab.Nodes.Count && i < d.Nodes.Count; i++)
        {
            Vector3 e = place(d.Nodes[(i + prefab.Origin) % d.Nodes.Count].Position) - prefab.Nodes[i].Position;
            worst = MathF.Max(worst, e.Length());
        }
        return worst;
    }
}

/// <summary>
///  Reads a collision file (.pmc, version 6): for each variant a list of simple bodies. Signs, lamps and gantries have
///  their physics there and not in the model.
/// </summary>
public static class CollisionShapes
{
    private const int Box = 1, Cylinder = 3, Capsule = 7, Convex = 8;

    /// <summary>Three corners per triangle, in the model's coordinates.</summary>
    /// <param name="variant">The variant's token; if the file does not know it, its first variant is used.</param>
    public static Vector3[] Read(byte[] file, ulong variant)
    {
        var all = new List<Vector3>();
        int I(int at) => BitConverter.ToInt32(file, at);
        float F(int at) => BitConverter.ToSingle(file, at);
        Vector3 V(int at) => new(F(at), F(at + 4), F(at + 8));
        if (I(0) != 6) return Array.Empty<Vector3>();
        int variants = I(8), names = I(24), pieces = I(32), lists = I(36), chosen = 0;
        if (variants <= 0) return Array.Empty<Vector3>();
        for (int i = 0; i < variants; i++)
            if (BitConverter.ToUInt64(file, names + 8 * i) == variant) chosen = i;

        for (int at = I(lists + 4 * chosen); at + 8 <= file.Length && I(at + 4) > 0; at += I(at + 4))
        {
            int kind = I(at);
            Vector3 middle = V(at + 24);
            var turn = new Quaternion(F(at + 40), F(at + 44), F(at + 48), F(at + 36)); // the file has w first
            void Face(Vector3 a, Vector3 b, Vector3 c)
            {
                all.Add(middle + Vector3.Transform(a, turn));
                all.Add(middle + Vector3.Transform(b, turn));
                all.Add(middle + Vector3.Transform(c, turn));
            }
            if (kind == Box)
            {
                Vector3 h = V(at + 52) / 2f;
                Vector3 C(int i) => new((i & 1) == 0 ? -h.X : h.X, (i & 2) == 0 ? -h.Y : h.Y, (i & 4) == 0 ? -h.Z : h.Z);
                foreach (var (a, b, c, d) in new[] { (0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5) })
                {
                    Face(C(a), C(b), C(c));
                    Face(C(a), C(c), C(d));
                }
            }
            else if (kind is Cylinder or Capsule)
            {
                float r = F(at + 52), h = F(at + 56) / 2f + (kind == Capsule ? r : 0f);
                Vector3 P(int i, float z) => new(r * MathF.Cos(i * MathF.Tau / 12f), r * MathF.Sin(i * MathF.Tau / 12f), z);
                for (int i = 0; i < 12; i++)
                {
                    Face(P(i, -h), P(i + 1, -h), P(i + 1, h));
                    Face(P(i, -h), P(i + 1, h), P(i, h));
                    Face(P(i, -h), P(i + 1, -h), new Vector3(0f, 0f, -h));
                    Face(P(i, h), P(i + 1, h), new Vector3(0f, 0f, h));
                }
            }
            else if (kind == Convex)
            {
                int piece = pieces + 16 * I(at + 52), corners = I(piece), points = I(piece + 8), order = I(piece + 12);
                Vector3 C(int i) => V(points + 12 * BitConverter.ToUInt16(file, order + 2 * i));
                for (int i = 0; i + 2 < corners; i += 3) Face(C(i), C(i + 1), C(i + 2));
            }
        }
        return all.ToArray();
    }
}
