using System.Numerics;
using System.Text;
using Autonomy;
using TruckLib;
using TruckLib.Models;

/// <summary>The size of trailer and load, from a small made-up game: one low loader you can own, one box trailer, one special transport.</summary>
static class LoadSizeTests
{
    /// <summary>Files in memory. Broken: every read throws.</summary>
    sealed class Disk : IFileSystem
    {
        public readonly Dictionary<string, byte[]> All = new();
        public bool Broken;
        public int Reads;
        public string this[string path] { set => All[path] = Encoding.UTF8.GetBytes("SiiNunit\n{\n" + value + "\n}\n"); }
        public char DirectorySeparator => '/';
        public bool FileExists(string path) => All.ContainsKey(path);
        public bool DirectoryExists(string path) => All.Keys.Any(k => k.StartsWith(path + "/"));
        public IList<string> GetFiles(string path) => All.Keys.Where(k => k.StartsWith(path + "/") && k.LastIndexOf('/') == path.Length).ToList();
        public byte[] ReadAllBytes(string path) { Reads++; return Broken ? throw new IOException("broken disk") : All.TryGetValue(path, out var b) ? b : throw new FileNotFoundException(path); }
        public string ReadAllText(string path) => Encoding.UTF8.GetString(ReadAllBytes(path));
        public string ReadAllText(string path, Encoding encoding) => encoding.GetString(ReadAllBytes(path));
        public Stream Open(string path) => new MemoryStream(ReadAllBytes(path));
        public string GetParent(string path) => path[..Math.Max(0, path.LastIndexOf('/'))];
    }

    // ---- collision files by hand ----

    static byte[] Bytes(params object[] values)
    {
        var w = new BinaryWriter(new MemoryStream());
        foreach (var v in values)
            switch (v)
            {
                case int i: w.Write(i); break;
                case float f: w.Write(f); break;
                case ulong u: w.Write(u); break;
                case Vector3 p: w.Write(p.X); w.Write(p.Y); w.Write(p.Z); break;
                case Quaternion q: w.Write(q.W); w.Write(q.X); w.Write(q.Y); w.Write(q.Z); break;
                case byte[] b: w.Write(b); break;
            }
        return ((MemoryStream)w.BaseStream).ToArray();
    }

    // type, size, ?, weight, name, position, turn, then what the shape needs
    static byte[] Shape(int type, Vector3 at, Quaternion turn, params object[] rest)
    {
        byte[] body = Bytes(rest);
        return Bytes(type, 52 + body.Length, 0, 0f, 0UL, at, turn, body);
    }
    static byte[] Box(Vector3 at, Vector3 size, Quaternion? turn = null) => Shape(1, at, turn ?? Quaternion.Identity, size);

    static byte[] Pmc(Vector3[] corners, params (string Name, byte[][] Shapes)[] variants)
    {
        int names = 0x28, lists = names + 8 * variants.Length, table = lists + 4 * variants.Length, points = table + 16, at = points + 12 * corners.Length;
        var starts = new List<object>();
        var data = new List<object>();
        foreach (var (_, shapes) in variants)
        {
            starts.Add(at);
            foreach (var s in shapes) { data.Add(s); at += s.Length; }
            data.Add(6); data.Add(-1); at += 8;
        }
        return Bytes(new object[] { 6, 0, variants.Length, 0, 1, 0, names, 0, table, lists }.Concat(variants.Select(v => (object)new Token(v.Name).Value)).Concat(starts)
            .Concat(new object[] { 0, corners.Length, points, 0 }).Concat(corners.Select(c => (object)c)).Concat(data).ToArray());
    }
    static byte[] Pmc(params byte[][] shapes) => Pmc(new Vector3[1], ("default", shapes));

    // A model that is nothing but named spots; each variant shows its own part.
    static void Spots(Disk disk, string path, params (string Variant, (string Name, Vector3 At)[] Spots)[] parts)
    {
        var model = new Model();
        model.Looks.Clear(); model.Variants.Clear(); model.Parts.Clear();
        model.Looks.Add(new Look("default"));
        foreach (var (variant, spots) in parts)
        {
            var part = new Part(variant);
            foreach (var (name, at) in spots) part.Locators.Add(new Locator { Name = name, Position = at, Scale = 1f, Rotation = Quaternion.Identity, HookupOffset = -1 });
            model.Parts.Add(part);
            var v = new Variant(variant);
            foreach (var other in parts) v.Attributes.Add(new PartAttribute { Type = 0, Tag = "visible", Value = other.Variant == variant ? 1u : 0u });
            model.Variants.Add(v);
        }
        var pmd = new MemoryStream(); var pmg = new MemoryStream();
        model.SerializePmd(new BinaryWriter(pmd)); model.SerializePmg(new BinaryWriter(pmg));
        disk.All[path + ".pmd"] = pmd.ToArray(); disk.All[path + ".pmg"] = pmg.ToArray();
    }

    static readonly Vector3 Hook = new(0f, 1f, -4f);
    static readonly Vector3[] Wheels = { new(-1f, 0.5f, 5f), new(1f, 0.5f, 5f) };

    static Disk Game()
    {
        var d = new Disk();
        const string own = "/def/vehicle/trailer_owned/test.low";
        d["/def/vehicle/trailer_defs/test.low.single_3.plain.sii"] = "";
        d[own + "/configurations/single_3.sii"] = $"trailer_configuration : .single_3\n{{\n chassis[]: \"{own}/chassis/low.sii\"\n}}";
        d[own + "/configurations/single_3/plain.sii"] = $"trailer_body_set : .plain\n{{\n trailer_definition: trailer_def.test.low.single_3.plain\n body[]: \"{own}/body/plain.sii\"\n}}";
        d[own + "/chassis/low.sii"] = "accessory_chassis_data : low.test.low.chassis {\n detail_model: \"/m/low.pmd\" // the deck\n collision: \"/m/low.pmc\"\n variant: long\n}";
        d[own + "/body/plain.sii"] = "accessory_trailer_body_data : plain.test.low.body\n{\n body_type: lowloader\n cargo_loading_methods[]: area\n cargo_loading_methods[]: custom\n cargo_custom_loads_path: \"/def/custom/low\"\n}";
        d.All["/m/low.pmc"] = Pmc(new Vector3[1], ("short", new[] { Box(new(0f, 0.6f, 0f), new(2.5f, 0.8f, 8f)) }), ("long", new[] { Box(new(0f, 0.6f, 0f), new(2.5f, 0.8f, 14f)) }));
        // The long one has a deck of 10 m and a short place on its neck; the short one's own places must not be used.
        Spots(d, "/m/low",
            ("long", new[] { ("hook", Hook), ("wheel_l_0", Wheels[0]), ("wheel_r_0", Wheels[1]), ("cargo", new Vector3(0f, 1f, 2f)), ("larea_s_0", new Vector3(-1.2f, 1f, -3f)), ("larea_e_0", new Vector3(1.2f, 1f, 7f)), ("larea_s_1", new Vector3(-1.2f, 1.6f, -7f)), ("larea_e_1", new Vector3(1.2f, 1.6f, -4f)) }),
            ("short", new[] { ("cargo", new Vector3(0f, 9f, 0f)), ("larea_s_0", new Vector3(-1.2f, 9f, -3f)), ("larea_e_0", new Vector3(1.2f, 9f, 3f)), ("larea_s_2", new Vector3(-1.2f, 9f, -3f)), ("larea_e_2", new Vector3(1.2f, 9f, 20f)) }));

        // A digger that stands on the deck: 3.4 m wide, 3 m high, 8 m long. And one that must stand at an exact spot, turned a quarter.
        d["/def/vehicle/cargo/digger/model_1.sii"] = "cargo_model_match : .m\n{\n loading_method: area\n data_path[]: \"/def/vehicle/cargo/digger/accessory_1.sii\"\n dimensions: (2.49, 1.0, 1.0)\n}";
        d["/def/vehicle/cargo/digger/accessory_1.sii"] = "accessory_cargo_data : digger.cargo\n{\n collision: \"/m/digger.pmc\"\n}";
        d.All["/m/digger.pmc"] = Pmc(Box(new(0f, 1.5f, 0f), new(3.4f, 3f, 8f)));
        d["/def/vehicle/cargo/blade/model_1.sii"] = "cargo_model_match : .m\n{\n loading_method: custom\n data_path[]: \"/def/vehicle/cargo/blade/accessory_1.sii\"\n}";
        d["/def/vehicle/cargo/blade/accessory_1.sii"] = "accessory_cargo_data : blade.cargo\n{\n collision: \"/m/blade.pmc\"\n}";
        d.All["/m/blade.pmc"] = Pmc(Box(new(0f, 0.5f, 0f), new(12f, 1f, 2f)));
        d["/def/custom/low/blade.sii"] = "cargo_custom_load_data : .b\n{\n cargo_token: blade\n offset: (0.5, 0.2, 1)\n rotation: (0, 90, 0)\n}";
        d["/def/vehicle/cargo/crate/model_1.sii"] = "cargo_model_match : .m\n{\n loading_method: area\n data_path[]: \"/def/vehicle/cargo/crate/accessory_1.sii\"\n}";
        d["/def/vehicle/cargo/crate/accessory_1.sii"] = "accessory_cargo_data : crate.cargo\n{\n collision: \"/m/crate.pmc\"\n}";
        d.All["/m/crate.pmc"] = Pmc(Box(new(0f, 0.5f, 0f), new(1f, 1f, 1f)));

        d["/def/vehicle/cargo/beams/model_1.sii"] = "cargo_model_match : .m\n{\n loading_method: area\n data_path[]: \"/def/vehicle/cargo/beams/accessory_1.sii\"\n data_path[]: \"/def/vehicle/cargo/beams/accessory_2.sii\"\n}";
        d["/def/vehicle/cargo/beams/accessory_1.sii"] = "accessory_cargo_data : short.beams.cargo\n{\n collision: \"/m/beams_9.pmc\"\n}";
        d["/def/vehicle/cargo/beams/accessory_2.sii"] = "accessory_cargo_data : long.beams.cargo\n{\n collision: \"/m/beams_18.pmc\"\n}";
        d.All["/m/beams_9.pmc"] = Pmc(Box(new(0f, 0.5f, 0f), new(1f, 1f, 9f)));
        d.All["/m/beams_18.pmc"] = Pmc(Box(new(0f, 0.5f, 0f), new(1f, 1f, 18f)));

        // A company's box trailer, and a special transport that only its cargo names.
        d["/def/vehicle/trailer/box.sui"] = "trailer : trailer.box\n{\n accessories[]: .box.chassis\n accessories[]: .box.body\n trailer_definition: trailer_def.test.box.single_3.dry\n}\nvehicle_accessory : .box.chassis\n{\n data_path: \"/def/vehicle/trailer/box/chassis.sii\"\n}\nvehicle_accessory : .box.body\n{\n data_path: \"/def/vehicle/trailer/box/body.sii\"\n}";
        d["/def/vehicle/trailer/box/chassis.sii"] = "accessory_chassis_data : box.chassis\n{\n collision: \"/m/box.pmc\"\n}";
        d["/def/vehicle/trailer/box/body.sii"] = "accessory_trailer_body_data : box.body\n{\n body_type: dryvan\n}";
        d["/def/vehicle/trailer/van.sui"] = "trailer : trailer.van\n{\n accessories[]: .van.chassis\n accessories[]: .van.body\n}\nvehicle_accessory : .van.chassis\n{\n data_path: \"/def/vehicle/trailer/box/chassis.sii\"\n}\nvehicle_accessory : .van.body\n{\n data_path: \"/def/vehicle/trailer/van/body.sii\"\n}";
        d["/def/vehicle/trailer/van/body.sii"] = "accessory_trailer_body_data : van.body\n{\n body_type: dryvan\n cargo_loading_methods[]: pallets\n}";
        d.All["/m/box.pmc"] = Pmc(Box(new(0f, 2f, 0f), new(2.5f, 4f, 13.6f)));
        d["/def/vehicle/trailer/heavy.sui"] = "trailer : trailer.heavy_12\n{\n accessories[]: .heavy.chassis\n accessories[]: .heavy.body\n}\nvehicle_accessory : .heavy.chassis\n{\n data_path: \"/def/vehicle/trailer/heavy/chassis.sii\"\n}\nvehicle_accessory : .heavy.body\n{\n data_path: \"/def/vehicle/trailer/heavy/body.sii\"\n}";
        d["/def/vehicle/trailer/heavy/body.sii"] = "accessory_trailer_body_data : heavy.body\n{\n body_type: lowbed\n cargo_loading_methods[]: custom\n cargo_custom_loads_path: \"/def/custom/heavy\"\n}";
        d["/def/custom/heavy/mill.sii"] = "cargo_custom_load_data : .m\n{\n cargo_token: mill\n offset: (0, 0, 0)\n rotation: (0, 0, 0)\n}";
        d["/def/vehicle/trailer/heavy/chassis.sii"] = "accessory_chassis_data : heavy.chassis\n{\n collision: \"/m/heavy.pmc\"\n}";
        d.All["/m/heavy.pmc"] = Pmc(Box(new(0f, 0.5f, 2f), new(3f, 1f, 20f)));
        d["/def/cargo/mill/heavy.sii"] = "trailer_def : trailer_def.heavy.mill\n{\n trailer: trailer.heavy_12\n}";
        d["/def/vehicle/cargo/mill/model_1.sii"] = "cargo_model_match : .m\n{\n loading_method: custom\n data_path[]: \"/def/vehicle/cargo/mill/accessory_1.sii\"\n}";
        d["/def/vehicle/cargo/mill/accessory_1.sii"] = "accessory_cargo_data : mill.cargo\n{\n collision: \"/m/mill.pmc\"\n}";
        d.All["/m/mill.pmc"] = Pmc(Box(new(0f, 3.5f, 0f), new(5.6f, 4f, 6f)));
        return d;
    }

    static TrailerKey Trailer(string id, string accessory = "", string body = "", Vector3[]? wheels = null, Vector3? hook = null) => new(id, accessory, body, "", 0, 1, hook ?? Hook, wheels ?? Array.Empty<Vector3>());

    static bool Is(float a, float b, float by = 0.011f) => MathF.Abs(a - b) <= by;
    static bool Is(Extent? e, Vector3 min, Vector3 max) => e is { } x && Vector3.Distance(x.Min, min) < 0.01f && Vector3.Distance(x.Max, max) < 0.01f;

    public static void Run(Action<string, bool> check)
    {
        // ---- collision files ----
        var quarter = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2f);
        check("a box is read with its place and size", Is(Hull.Read(Pmc(Box(new(1f, 2f, 3f), new(2f, 4f, 6f)))), new(0f, 0f, 0f), new(2f, 4f, 6f)));
        check("a turned box swaps its sides", Is(Hull.Read(Pmc(Box(Vector3.Zero, new(2f, 4f, 6f), quarter))), new(-3f, -2f, -1f), new(3f, 2f, 1f)));
        check("a drum on its side is as high as it is thick, not longer than it is", Is(Hull.Read(Pmc(Shape(7, Vector3.Zero, Quaternion.Identity, 1f, 4f))), new(-1f, -1f, -2f), new(1f, 1f, 2f)));
        check("a standing drum too", Is(Hull.Read(Pmc(Shape(7, Vector3.Zero, Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI / 2f), 1f, 4f))), new(-1f, -2f, -1f), new(1f, 2f, 1f)));
        check("a lump of corners is read", Is(Hull.Read(Pmc(new Vector3[] { new(-1, 0, 0), new(2, 0, 0), new(0, 3, 1) }, ("default", new[] { Shape(8, new(0f, 1f, 0f), Quaternion.Identity, 0) }))), new(-1f, 1f, 0f), new(2f, 4f, 1f)));
        var twoWays = Pmc(new Vector3[1], ("short", new[] { Box(Vector3.Zero, new(2f, 2f, 8f)) }), ("long", new[] { Box(Vector3.Zero, new(2f, 2f, 14f)) }));
        check("each variant has its own size", Is(Hull.Read(twoWays, "long")!.Value.Size.Z, 14f) && Is(Hull.Read(twoWays, "short")!.Value.Size.Z, 8f));
        check("an unknown variant gives the first", Is(Hull.Read(twoWays, "other")!.Value.Size.Z, 8f));
        bool calm = Hull.Read(Array.Empty<byte>()) == null && Hull.Read(new byte[200]) == null && Hull.Read(Pmc(Shape(99, Vector3.Zero, Quaternion.Identity, 0))) == null;
        for (int cut = 0; cut < twoWays.Length; cut += 3) Hull.Read(twoWays[..cut]);
        check("a broken collision file gives nothing, and no crash", calm);

        // ---- putting the two together ----
        Extent deck = new(new(-1.25f, 0f, -7f), new(1.25f, 1f, 7f));
        var box = LoadBox.Of(deck, new(new(-1.2f, 0.9f, -9f), new(2f, 4.5f, 7.5f)), "x", true);
        check("left and right are kept apart", Is(box.Left, 1.25f) && Is(box.Right, 2f) && Is(box.HalfWidth, 2f));
        check("a load over the front and the back is measured from the trailer's ends", Is(box.FrontOverhang, 2f) && Is(box.RearOverhang, 0.5f) && Is(box.Front, 9f) && Is(box.Rear, -7.5f));
        check("what sticks out sideways starts at the load's underside", Is(box.Floor, 0.9f) && box.Wide && box.High && box.Long);
        var plain = LoadBox.Of(new(new(-1.6f, 0f, -7f), new(1.6f, 1f, 7f)), Extent.None, "x", true);
        check("a wide empty trailer is no oversize load, but keeps its width", !plain.Wide && Is(plain.HalfWidth, 1.6f) && plain.Floor == 0f);
        check("the standard trailer is neither wide, high nor long", LoadBox.Standard is { Wide: false, High: false, Long: false, Sure: false });

        // ---- finding it in the files ----
        var disk = Game();
        var sizes = new LoadSize(disk);
        var digger = sizes.Of(Trailer("test.low.single_3.plain"), "digger", true);
        check("a digger on your low loader: its width and its height on the deck", digger.Sure && Is(digger.LoadWidth, 3.4f) && Is(digger.HalfWidth, 1.7f) && Is(digger.Height, 4f));
        check("it stands on the deck, not on the neck, and not where another variant has its places", Is(digger.FrontOverhang, 0f) && Is(digger.RearOverhang, 0f) && Is(digger.Length, 14f));
        check("the size written in the cargo's definition is not believed", digger.Wide);
        check("a crate that fits on the neck may be there too", Is(sizes.Of(Trailer("test.low.single_3.plain"), "crate", true).Height, 2.6f));
        var beams = sizes.Of(Trailer("test.low.single_3.plain"), "beams", true);
        check("of goods that come in several lengths, those that fit the deck count", beams.RearOverhang == 0f && beams.FrontOverhang == 0f && Is(beams.Height, 2f));
        var blade = sizes.Of(Trailer("test.low.single_3.plain"), "blade", true);
        check("a load with an exact place is put there, turned as it should be", blade.Sure && Is(blade.LoadWidth, 2f) && Is(blade.Right, 1.5f) && Is(blade.Height, 2.2f) && Is(blade.RearOverhang, 2f));
        var empty = sizes.Of(Trailer("test.low.single_3.plain"), "digger", false);
        check("an empty trailer is only itself", Is(empty.HalfWidth, 1.25f) && Is(empty.Height, 1f) && empty.LoadWidth == 0f);
        var dry = sizes.Of(Trailer("trailer.box", body: "dryvan"), "digger", true);
        check("what is inside a box trailer does not show", dry.Sure && Is(dry.HalfWidth, 1.25f) && Is(dry.Height, 4f) && dry.LoadWidth == 0f && !dry.Wide);
        var odd = sizes.Of(Trailer("trailer.van"), "blade", true);
        check("a load that has no way to stand on this trailer does not make it oversize, and is not called sure", !odd.Sure && !odd.Wide && !odd.High && odd.RearOverhang == 0f && Is(odd.HalfWidth, 1.25f));
        check("names are understood with and without their beginning, in capitals too", new[] { "trailer_def.test.low.single_3.plain", "test.low", "TEST.LOW.single_3.plain", "vehicle.test.low.single_3" }
            .All(id => Is(sizes.Of(Trailer(id), "digger", true).LoadWidth, 3.4f)));
        check("so are cargo names", Is(sizes.Of(Trailer("test.low"), "cargo.digger", true).LoadWidth, 3.4f));

        var mill = sizes.Of(Trailer("something_new"), "mill", true);
        check("a special transport is found through its cargo", mill.Sure && Is(mill.LoadWidth, 5.6f) && Is(mill.Height, 5.5f) && Is(mill.Length, 20f));
        var byWheels = sizes.Of(Trailer("", wheels: Wheels), "digger", true);
        check("a trailer without a name is found by its hitch and wheels", byWheels.Sure && Is(byWheels.Length, 14f) && byWheels.Wide);

        var lost = sizes.Of(Trailer("mod.unknown.x", wheels: new[] { new Vector3(-1f, 0.5f, 4f), new Vector3(1f, 0.5f, 4f) }), "", false);
        check("a trailer with a name from a mod is not looked for by its wheels", !sizes.Of(Trailer("mod.unknown.y", wheels: Wheels), "digger", true).Sure);
        check("an unknown trailer is taken for a usual one and not called sure", !lost.Sure && Is(lost.HalfWidth, 1.275f) && Is(lost.Height, 4f) && !lost.Wide);
        var carried = sizes.Of(Trailer("mod.unknown.x"), "digger", true);
        check("but its load still counts", !carried.Sure && carried.Wide && Is(carried.HalfWidth, 1.7f) && Is(carried.Height, 4.2f, 0.05f));
        check("a cargo nobody knows changes nothing", Is(sizes.Of(Trailer("test.low"), "mod_cargo", true).HalfWidth, 1.25f));

        int reads = disk.Reads;
        for (int i = 0; i < 100; i++) sizes.Of(Trailer("test.low.single_3.plain"), "digger", true);
        check("an answer is remembered: no file is read twice for it", disk.Reads == reads);

        var bad = new LoadSize(new Disk { Broken = true, All = { ["/def/vehicle/trailer_owned/test.low/configurations/single_3.sii"] = new byte[3] } });
        var guess = bad.Of(Trailer("test.low"), "digger", true);
        check("with a broken disk it falls back to the standard trailer and says so", !guess.Sure && Is(guess.HalfWidth, 1.275f) && bad.Problems.Count > 0);
        var torn = Game();
        foreach (string f in torn.All.Keys.Where(k => k.StartsWith("/m/")).ToList()) torn.All[f] = torn.All[f][..(torn.All[f].Length / 2)];
        check("cut off files do no harm", new LoadSize(torn).Of(Trailer("test.low"), "digger", true) is { Sure: false });
        check("missing names do no harm", new LoadSize(Game()).Of(new TrailerKey(null!, null!, null!, null!, 0, 1, Vector3.Zero, Array.Empty<Vector3>()), null!, true) is { Sure: false });
    }
}
