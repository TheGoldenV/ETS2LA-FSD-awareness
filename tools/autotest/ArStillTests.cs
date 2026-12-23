using System.Numerics;
using Autonomy;

// "The PC is slower with those constantly moving arrows": the picture lies still on the road unless asked to move.
public static class ArStillTests
{
    sealed class Paper : IArCanvas
    {
        public readonly List<ArVertex> Drawn = new();
        public void Triangles(ReadOnlySpan<ArVertex> v, ReadOnlySpan<ushort> i) => Drawn.AddRange(v.ToArray());
        public Vector2 TextSize(string t, float p, bool b) => new(t.Length * p * 0.5f, p);
        public void Text(Vector2 a, string t, float p, bool b, uint c) { }
    }

    public static void Run(Action<string, bool> check)
    {
        // Straight ahead (north), a wall to stop at, a place to stand on and a few laser hits.
        var path = Enumerable.Range(0, 40).Select(i => new Vector3(0, 0, -i * 2f)).ToArray();
        var view = new View { Path = path, Speeds = path.Select(_ => 12f).ToArray(), Hits = Enumerable.Range(0, 20).Select(i => (new Vector3(4, 0.5f, -5 - i), false)).ToArray() };
        ArEye Eye(Vector3 anchor)
        {
            var from = new Vector3(0, 2.6f, 2) - anchor;
            return new ArEye(Matrix4x4.CreateLookAt(from, from + new Vector3(0, -0.1f, -1), Vector3.UnitY), Matrix4x4.CreatePerspectiveFieldOfView(1f, 16f / 9f, 0.1f, 1000f), Vector3.Zero, 1920, 1080);
        }
        (int Corners, bool Same) Two(bool moving)
        {
            var picture = new ArPicture { Density = ArDensity.Full, Moving = moving };
            var rig = new[] { new ArSolid(new Box(new Vector2(0, 4), new Vector2(0, -1), 3f, 1.25f), 0f, 3.9f) };
            for (int i = 0; i < 40; i++) picture.Build(new ArInput { Time = i * 0.1, View = view, Rig = rig, Speed = 12f, Route = path, Lane = path, Reach = 150f });
            // Later than 0.3 s after the last picture nothing is carried on any more: what still changes moves by itself.
            Paper a = new(), b = new();
            picture.Paint(a, Eye, 4.4); picture.Paint(b, Eye, 4.6);
            return (a.Drawn.Count, a.Drawn.SequenceEqual(b.Drawn));
        }
        var still = Two(false); var alive = Two(true);
        check($"the way ahead is drawn ({still.Corners} corners)", still.Corners > 200);
        check("two frames 0.2 s apart are the same picture", still.Same);
        check("with moving lights switched on they are not", !alive.Same && alive.Corners > 200);
        check("moving lights are off unless switched on", !new ArPicture().Moving && !new ArScene().Moving);
    }
}
