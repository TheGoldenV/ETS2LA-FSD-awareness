using System.Numerics;
using System.Text.Json;

namespace BlindSpotBeeper;

/// <summary>One frame for the overlay: flat polygons in 3D and a few lines of text.</summary>
public sealed class VizScene
{
    private sealed record Shape(bool truck, float[] p, string? fill, string? stroke);
    private sealed record Text(string s, string c);

    private readonly List<Shape> shapes = new();
    private readonly List<Text> text = new();
    private readonly HashSet<string> marked = new();
    private float[][] rig = Array.Empty<float[]>();

    public int Shapes => shapes.Count;

    /// <param name="onTruck">Points are relative to the truck, not world coordinates.</param>
    public void Polygon(bool onTruck, IReadOnlyList<Vector3> points, string? fill, string? stroke = null)
    {
        if (points.Count < 3 || points.Any(p => !float.IsFinite(p.X + p.Y + p.Z))) return;
        shapes.Add(new Shape(onTruck, points.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray(), fill, stroke));
    }

    /// <summary>A strip along a line of world points.</summary>
    public void Ribbon(IReadOnlyList<Vector3> line, float width, string fill)
    {
        for (int i = 1; i < line.Count; i++)
        {
            Vector3 along = line[i] - line[i - 1];
            var across = new Vector3(-along.Z, 0, along.X);
            if (across.LengthSquared() < 1e-4f) continue;
            across = Vector3.Normalize(across) * (width / 2);
            Polygon(false, new[] { line[i - 1] - across, line[i - 1] + across, line[i] + across, line[i] - across }, fill);
        }
    }

    /// <summary>Put a red box on this vehicle. The page draws it on its own model, so it cannot lag behind.</summary>
    public void Mark(int vehicle) => marked.Add(vehicle.ToString());

    public void Say(string line, string color) => text.Add(new Text(line, color));

    /// <summary>Where the truck and its trailers are, from the truck's own position: what is close to them glows.</summary>
    public void Stand(IEnumerable<Autonomy.Box> boxes, Vector3 truck) =>
        rig = boxes.Take(4).Select(b => new[] { b.Centre.X - truck.X, b.Centre.Y - truck.Z, b.Forward.X, b.Forward.Y, b.HalfLength, b.HalfWidth }).Where(b => b.All(float.IsFinite)).ToArray();

    public string ToJson() => JsonSerializer.Serialize(new { shapes, text, marked, rig });
}
