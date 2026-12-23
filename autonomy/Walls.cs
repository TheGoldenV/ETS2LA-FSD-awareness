using System.Numerics;
using System.Runtime.CompilerServices;

namespace Autonomy;

/// <summary>
///  The invisible walls the game closes a road with: the red X at the edge of the map, of a town and of a DLC you do not have.
///  They are ordinary objects in the map files. Of 931 near the recorded drives one was ever driven through.
/// </summary>
public sealed class Walls
{
    private const float Half = 0.4f;      // m to each side of a line that must be free of wall

    public static readonly Walls None = new(Array.Empty<Solid>());
    /// <summary>Those around the truck now, for whoever needs them. Never null.</summary>
    public static Walls Now { get => Doubted ? None : now; set => now = value; }
    private static volatile Walls now = None;
    /// <summary>The scan was wrong around here: its walls do not count either.</summary>
    public static volatile bool Doubted;

    private readonly ObstacleField field;
    private readonly (Vector2 Min, Vector2 Max)[] places;
    private readonly ConditionalWeakTable<Vector3[], object> judged = new();

    public Walls(IReadOnlyList<Solid> solids)
    {
        field = solids.Count == 0 ? ObstacleField.Empty : ObstacleField.Join(solids.Select(s => s.Columns).ToArray());
        places = solids.Select(s => (s.Min - new Vector2(1f), s.Max + new Vector2(1f))).ToArray();
    }

    public int Count => places.Length;

    public static bool Is(Solid s) => s.File.Contains("direction_blocker") || s.File.Contains("wall/invisible");

    /// <summary>Metres from the first point to where a wall stands across the line, null when none does.</summary>
    public float? Across(IReadOnlyList<Vector3> line, float within = float.MaxValue)
    {
        if (places.Length == 0) return null;
        float run = 0f;
        for (int i = 0; i + 1 < line.Count && run < within; i++)
        {
            Vector2 a = new(line[i].X, line[i].Z), b = new(line[i + 1].X, line[i + 1].Z);
            float length = Vector2.Distance(a, b);
            if (length < 1e-3f) continue;
            if (Near(a, b))
            {
                Vector2 way = (b - a) / length;
                for (float s = 0f; s < length; s += 0.6f)
                    if (field.Hits(new Box(a + way * s, way, 0.35f, Half), line[i].Y + (line[i + 1].Y - line[i].Y) * s / length)) return run + s;
            }
            run += length;
        }
        return null;
    }

    /// <summary>The same as yes or no for a lane of the map, remembered per lane.</summary>
    public bool Closes(Vector3[] lane) => places.Length > 0 && (bool)judged.GetValue(lane, l => Across(l) != null);

    private bool Near(Vector2 a, Vector2 b)
    {
        Vector2 min = Vector2.Min(a, b), max = Vector2.Max(a, b);
        foreach (var p in places) if (max.X >= p.Min.X && min.X <= p.Max.X && max.Y >= p.Min.Y && min.Y <= p.Max.Y) return true;
        return false;
    }
}
