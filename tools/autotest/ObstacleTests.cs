using System.Numerics;
using Autonomy;

/// <summary>The obstacle field on shapes whose answers are known: walls, poles, kerbs, roofs, slopes, rays, and collision files.</summary>
public static class ObstacleTests
{
    private const float Road = 50f; // the road's height: nothing may depend on it being 0

    // A flat four-cornered face.
    private static Vector3[] Quad(Vector3 a, Vector3 b, Vector3 c, Vector3 d) => [a, b, c, a, c, d];

    private static Vector3[] Wall(float x0, float z0, float x1, float z1, float lo, float hi) =>
        Quad(new(x0, Road + lo, z0), new(x1, Road + lo, z1), new(x1, Road + hi, z1), new(x0, Road + hi, z0));

    private static Vector3[] Block(float x, float z, float half, float lo, float hi) =>
        [.. Wall(x - half, z - half, x + half, z - half, lo, hi), .. Wall(x + half, z - half, x + half, z + half, lo, hi),
         .. Wall(x + half, z + half, x - half, z + half, lo, hi), .. Wall(x - half, z + half, x - half, z - half, lo, hi)];

    private static ObstacleField Field(params Vector3[][] shapes) => ObstacleField.Join(shapes.Select(s => ObstacleBuilder.Columns(s)).ToList());

    // A truck of 6.2 by 2.54 m, heading north (-Z), its middle here.
    private static Box Truck(float x, float z) => new(new(x, z), new(0f, -1f), 3.1f, 1.27f);

    private static bool Near(float a, float b, float by) => MathF.Abs(a - b) <= by;

    public static void Run(Action<string, bool> check)
    {
        Walls(check);
        Heights(check);
        Slopes(check);
        Rays(check);
        Joining(check);
        Files(check);
        Scan(check);
    }

    private static void Walls(Action<string, bool> check)
    {
        var wall = Field(Wall(2f, -20f, 2f, 20f, 0f, 1f)); // 2 m to the right, along the way
        check("a wall 0.73 m beside the truck does not touch it", !wall.Hits(Truck(0f, 0f), Road));
        check("the same wall touches a truck 0.9 m nearer", wall.Hits(Truck(0.9f, 0f), Road));
        check("a margin of 0.9 m makes the wall count as touched", wall.Hits(Truck(0f, 0f), Road, 0.9f));
        var (left, right) = wall.Room(Truck(0f, 0f), Road);
        check($"the room on the right is 0.73 m ({right:F2})", Near(right, 0.73f, 0.1f));
        check($"the room on the free left is the full reach ({left:F2})", left == 3f);
        check("a truck standing in the wall has less than no room", wall.Room(Truck(1.2f, 0f), Road).Right < 0f);
        check("a wall leaves no gap that a truck across it could slip through", Enumerable.Range(-150, 300).All(i => wall.Hits(new Box(new(2f, i / 10f), new(1f, 0f), 0.2f, 0.06f), Road)));

        var slanted = Field(Wall(-10f, -10f, 10f, 10f, 0f, 1f));
        check("a slanted wall is solid along its whole length", Enumerable.Range(-95, 190).All(i => slanted.Near(new(i / 10f, i / 10f), 0.15f, Road).Any()));
        check("a slanted wall is thin: nothing 0.3 m beside it", slanted.All.ToArray().All(c => MathF.Abs(c.X - c.Z) / MathF.Sqrt(2f) < 0.15f));

        var pole = Field(Block(5f, -30f, 0.1f, 0f, 6f));
        check("a pole in the way is hit", pole.Hits(Truck(5f, -30f), Road));
        check("a pole 0.3 m beside the truck is not", !pole.Hits(Truck(5f + 1.27f + 0.4f, -30f), Road));
        check("a pole behind the truck is not in its room", pole.Room(Truck(4f, -40f), Road) == (3f, 3f));
        check("an empty field never hits and gives full room", !ObstacleField.Empty.Hits(Truck(0f, 0f), Road) && ObstacleField.Empty.Room(Truck(0f, 0f), Road) == (3f, 3f));
    }

    private static void Heights(Action<string, bool> check)
    {
        check("a kerb of 0.2 m is no obstacle", !Field(Block(0f, 0f, 1f, -0.5f, 0.2f)).Hits(Truck(0f, 0f), Road));
        check("a toll island of 0.6 m is one", Field(Block(0f, 0f, 1f, -0.5f, 0.6f)).Hits(Truck(0f, 0f), Road));
        var beam = Field(Wall(-5f, 0f, 5f, 0f, 4.5f, 5.5f));
        check("a beam 4.5 m up is no obstacle", !beam.Hits(Truck(0f, 0f), Road));
        check("the same beam is one for a load 4.8 m high", beam.Hits(Truck(0f, 0f), Road, 0f, 4.8f));
        check("a beam 3.8 m up is an obstacle", Field(Wall(-5f, 0f, 5f, 0f, 3.8f, 5f)).Hits(Truck(0f, 0f), Road));
        check("a floor and a ceiling are never solid", ObstacleBuilder.Columns(Quad(new(-5f, Road + 1f, -5f), new(5f, Road + 1f, -5f), new(5f, Road + 1f, 5f), new(-5f, Road + 1f, 5f))).Length == 0);
        var bridge = Field(Wall(-5f, 0f, 5f, 0f, -8f, -1f));
        check("a wall below the bridge the truck drives on is no obstacle", !bridge.Hits(Truck(0f, 0f), Road));
        var both = Field([.. Wall(-5f, 0f, 5f, 0f, 0f, 0.2f), .. Wall(-5f, 0f, 5f, 0f, 4.5f, 6f)]);
        check("a kerb with a beam above it leaves the way between them free", !both.Hits(Truck(0f, 0f), Road));
    }

    private static void Slopes(Action<string, bool> check)
    {
        // A bank that rises 4 m within 3 m of width, starting 2 m right of the middle: 53 degrees.
        Vector3[] bank = Quad(new(2f, Road, -20f), new(2f, Road, 20f), new(5f, Road + 4f, 20f), new(5f, Road + 4f, -20f));
        var field = Field(bank);
        check("the foot of a steep bank is low", field.All.ToArray().Where(c => c.X < 2.15f).All(c => c.Hi < Road + 0.35f));
        check("the top of a steep bank is not solid down to the road", field.All.ToArray().Where(c => c.X > 4.8f).All(c => c.Lo > Road + 3.5f));
        check("a truck may stand at the foot of the bank", !field.Hits(Truck(0.8f, 0f), Road));
        check("a truck 1 m into the bank is stopped", field.Hits(Truck(1.75f, 0f), Road));
        check("a bank of 35 degrees is ground, not a wall", ObstacleBuilder.Columns(Quad(new(0f, Road, 0f), new(0f, Road, 9f), new(10f, Road + 7f, 9f), new(10f, Road + 7f, 0f))).Length == 0);

        // A round tunnel of 6 m radius around the road: free inside, solid at the sides.
        var arch = new List<Vector3>();
        for (int i = 0; i < 16; i++)
        {
            Vector3 P(int k, float z) => new(-6f * MathF.Cos(k * MathF.PI / 16f), Road + 6f * MathF.Sin(k * MathF.PI / 16f), z);
            arch.AddRange(Quad(P(i, -10f), P(i, 10f), P(i + 1, 10f), P(i + 1, -10f)));
        }
        var tunnel = Field(arch.ToArray());
        check("a tunnel is free in the middle", !tunnel.Hits(Truck(0f, 0f), Road));
        check("a tunnel is free where its arch is above the truck", !tunnel.Hits(Truck(2.4f, 0f), Road));
        check("a tunnel's side stops the truck", tunnel.Hits(Truck(4.7f, 0f), Road));
    }

    private static void Rays(Action<string, bool> check)
    {
        var field = Field(Wall(-5f, -30f, 5f, -30f, 0f, 1f), Block(20f, 0f, 0.1f, 0f, 3f));
        float? ahead = field.Ray(new(0f, 0f), new(0f, -1f), Road + 0.7f, 60f);
        check($"a ray finds the wall 30 m ahead ({ahead:F2})", ahead is { } a && Near(a, 30f, 0.15f));
        check("a ray over the wall finds nothing", field.Ray(new(0f, 0f), new(0f, -1f), Road + 1.5f, 60f) == null);
        check("a ray that ends before the wall finds nothing", field.Ray(new(0f, 0f), new(0f, -1f), Road + 0.7f, 25f) == null);
        check("a ray the other way finds nothing", field.Ray(new(0f, 0f), new(0f, 1f), Road + 0.7f, 60f) == null);
        check("a ray does not slip past a 0.2 m pole", field.Ray(new(0f, 0f), new(1f, 0f), Road + 0.7f, 60f) is { } p && Near(p, 19.9f, 0.15f));
    }

    private static void Joining(Action<string, bool> check)
    {
        Vector3[][] shapes = [Wall(-30f, -7f, 25f, 13f, 0f, 1f), Block(-3f, 4f, 0.5f, 0f, 2f), Block(-3.9f, -4.1f, 0.3f, 1f, 3f)];
        var joined = Field(shapes);
        var plain = new ObstacleField(shapes.SelectMany(s => ObstacleBuilder.Columns(s)));
        check("a joined field holds every column once", joined.Count == plain.Count && joined.All.ToArray().ToHashSet().SetEquals(plain.All.ToArray()));
        bool same = true;
        for (int i = 0; i < 400; i++)
        {
            var at = new Vector2(-35f + i % 20 * 3.3f, -20f + i / 20 * 2.1f);
            float turn = i * 0.37f;
            var box = new Box(at, new(MathF.Sin(turn), MathF.Cos(turn)), 3.1f, 1.27f);
            same &= joined.Hits(box, Road) == plain.Hits(box, Road) && joined.Room(box, Road) == plain.Room(box, Road);
        }
        check("a joined field answers like one built in one go", same);
        check("joining nothing gives an empty field", ObstacleField.Join([]).Count == 0);
        var builder = new ObstacleBuilder();
        builder.Add(ObstacleBuilder.Columns(shapes[1]));
        check("finished columns can be put into a builder", builder.Build().Hits(Truck(-3f, 4f), Road));
        check("broken corners are left out", ObstacleBuilder.Columns([new(float.NaN, 0f, 0f), Vector3.One, Vector3.UnitX, Vector3.Zero, Vector3.Zero, Vector3.Zero]).Length == 0);
    }

    private static void Files(Action<string, bool> check)
    {
        // A collision file with two variants: a box of 2 x 4 x 6 m standing 2 m up, and a cylinder of 0.5 m lying along Z turned upright.
        byte[] file = new byte[300];
        void I(int at, int v) => BitConverter.TryWriteBytes(file.AsSpan(at), v);
        void F(int at, params float[] v) { for (int i = 0; i < v.Length; i++) BitConverter.TryWriteBytes(file.AsSpan(at + 4 * i), v[i]); }
        void Body(int at, int kind, int size, float[] place, float[] turn, float[] sizes) { I(at, kind); I(at + 4, size); F(at + 24, place); F(at + 36, turn); F(at + 52, sizes); }
        I(0, 6); I(4, 1); I(8, 2); I(24, 40); I(32, 56); I(36, 56);
        BitConverter.TryWriteBytes(file.AsSpan(40), 11UL);
        BitConverter.TryWriteBytes(file.AsSpan(48), 22UL);
        I(56, 64); I(60, 140);
        Body(64, 1, 64, [1f, 2f, 3f], [1f, 0f, 0f, 0f], [2f, 4f, 6f]); I(128, -1); I(132, -1);
        Body(140, 3, 60, [0f, 1.5f, 0f], [MathF.Sqrt(0.5f), MathF.Sqrt(0.5f), 0f, 0f], [0.5f, 3f]); I(200, -1); I(204, -1);
        (Vector3 Min, Vector3 Max) Reach(Vector3[] c) => (c.Aggregate(Vector3.Min), c.Aggregate(Vector3.Max));
        bool Like(Vector3 a, Vector3 b) => Vector3.Distance(a, b) < 0.02f;

        var (min, max) = Reach(CollisionShapes.Read(file, 11));
        check($"a box in a collision file has its size and place ({min} to {max})", Like(min, new(0f, 0f, 0f)) && Like(max, new(2f, 4f, 6f)));
        (min, max) = Reach(CollisionShapes.Read(file, 22));
        check($"a turned cylinder stands upright ({min} to {max})", Like(min, new(-0.5f, 0f, -0.5f)) && Like(max, new(0.5f, 3f, 0.5f)));
        check("an unknown variant falls back to the first", CollisionShapes.Read(file, 99).Length == CollisionShapes.Read(file, 11).Length);
        I(0, 5);
        check("a file of another version gives nothing", CollisionShapes.Read(file, 11).Length == 0);

        var mods = SceneFiles.Mods(["00:00:01.000 : [fs] device C:/mods/a.scs mounted to mod pool", "something else", "00:00:02.000 : [fs] device D:/x/b c.zip mounted to mod pool",
            "[fs] device C:/mods/a.scs mounted to mod pool", "[fs] device C:/mods/folder mounted to mod pool"]);
        check("the active mods are read from the game's log, once each and in order", mods.SequenceEqual(["C:/mods/a.scs", "D:/x/b c.zip"]));
    }

    private static void Scan(Action<string, bool> check)
    {
        static bool Wait(Func<bool> until) => SpinWait.SpinUntil(until, 3000);
        using var none = new SceneScan(() => null);
        check("a scan that was never told where the truck is covers nothing", !none.Covers(default) && none.Field.Count == 0);
        none.Update(new(10f, 10f));
        check("a scan without files says so", Wait(() => none.State.StartsWith("no map data")));
        check("a scan without files covers nothing", !none.Covers(new(10f, 10f)));
        using var broken = new SceneScan(() => throw new IOException("locked"));
        broken.Update(new(10f, 10f));
        check("a scan whose files cannot be opened names the reason", Wait(() => broken.State == "no map data: locked"));
        broken.Update(new(float.NaN, 0f));
        check("a truck without a position is ignored", !broken.Covers(new(float.NaN, 0f)));
    }
}
