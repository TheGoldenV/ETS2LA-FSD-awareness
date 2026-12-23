using System.Numerics;
using System.Runtime.InteropServices;
using System.Text.Json;
using Autonomy;
using BlindSpotBeeper;

// The soft shapes of solid things on the Visualization page, and how they get there.
public static class ShapesTests
{
    private static IEnumerable<Column> Wall(float x0, float z0, float x1, float z1, float lo, float hi)
    {
        int n = (int)MathF.Ceiling(Vector2.Distance(new(x0, z0), new(x1, z1)) / 0.1f);
        for (int i = 0; i <= n; i++) yield return new Column(x0 + (x1 - x0) * i / n, z0 + (z1 - z0) * i / n, lo, hi);
    }

    // Height above its foot, and the height of its top in the world, at a place in a square. NaN: nothing there.
    private static (float High, float Top) At(string? data, int tx, int tz, float x, float z)
    {
        if (data == null) return (0, float.NaN);
        int space = data.IndexOf(' ');
        float road = float.Parse(data[..space], System.Globalization.CultureInfo.InvariantCulture);
        var v = MemoryMarshal.Cast<byte, short>(Convert.FromBase64String(data[(space + 1)..]));
        int i = (int)MathF.Round((x - tx * Shapes.Square) / Shapes.Cell) + 1, j = (int)MathF.Round((z - tz * Shapes.Square) / Shapes.Cell) + 1, n = (j * Shapes.Nodes + i) * 2;
        return (v[n] / 100f, v[n + 1] == short.MinValue ? float.NaN : road + (v[n] + v[n + 1]) / 100f);
    }

    public static void Run(Action<string, bool> check)
    {
        var flat = Enumerable.Range(-40, 81).Select(i => new Vector3(i * 4, 10, 8)).ToArray();
        var wall = new ObstacleField(Wall(-20, 5, 40, 5, 10, 12));
        string? a = Shapes.Make(wall, 0, 0, flat), b = Shapes.Make(wall, 1, 0, flat);
        check($"a wall of 2 m stands 2 m high, its top a little rounded ({At(a, 0, 0, 8, 5).Top:F2} on a road at 10)", At(a, 0, 0, 8, 5).Top is > 11.8f and < 12.01f);
        check($"and is no wider than a metre and a half each side ({At(a, 0, 0, 8, 6.5f).High:F2} m)", At(a, 0, 0, 8, 6.5f).High < 0.05f && At(a, 0, 0, 8, 3.5f).High < 0.05f);
        check("two squares meet without a step", Enumerable.Range(0, 33).All(k => At(a, 0, 0, 16, k * 0.5f) is var l && At(b, 1, 0, 16, k * 0.5f) is var r && l.High == r.High && (l.Top == r.Top || float.IsNaN(l.Top) && float.IsNaN(r.Top))));
        var slant = Shapes.Make(new ObstacleField(Wall(1, 1, 14, 9, 10, 12)), 0, 0, flat);
        var crest = Enumerable.Range(8, 14).Select(i => i * 0.5f).Select(x => Enumerable.Range(0, 32).Max(k => At(slant, 0, 0, x, k * 0.5f).High)).ToList();
        check($"a slanted wall has an even top ({crest.Min():F2} to {crest.Max():F2} m)", crest.Max() - crest.Min() < 0.2f);
        check("empty land gives nothing to send", Shapes.Make(ObstacleField.Empty, 0, 0, flat) == null);
        check("a sign over the road is not drawn as standing on it", Shapes.Make(new ObstacleField(Wall(2, 5, 14, 5, 13, 15)), 0, 0, flat) == null);

        var island = Shapes.Make(new ObstacleField(Wall(2, 4, 14, 4, 10, 11).Concat(Wall(2, 6, 14, 6, 10, 11)).Concat(Wall(2, 4, 2, 6, 10, 11)).Concat(Wall(14, 4, 14, 6, 10, 11))), 0, 0, flat);
        check($"an island is filled ({At(island, 0, 0, 8, 5).High:F2} of 1 m in its middle)", At(island, 0, 0, 8, 5).High > 0.85f);
        var lane = Shapes.Make(new ObstacleField(Wall(0, 4, 16, 4, 10, 12).Concat(Wall(0, 7.5f, 16, 7.5f, 10, 12))), 0, 0, flat);
        check($"a lane of 3.5 m between two walls stays open ({At(lane, 0, 0, 8, 5.5f).High:F2} m in its middle)", At(lane, 0, 0, 8, 5.5f).High < 0.05f);

        // A road that climbs 6 in 100: the wall climbs with it, the house on the hill beside it is not shown.
        var climb = Enumerable.Range(-40, 81).Select(i => new Vector3(i * 4, 10 + i * 0.24f, 8)).ToArray();
        var up = new ObstacleField(Enumerable.Range(0, 1600).Select(i => new Column(i * 0.1f, 5, 10 + i * 0.006f, 11 + i * 0.006f)).Concat(Wall(130, 14, 140, 14, 26, 32)));
        string? high = Shapes.Make(up, 8, 0, climb);
        check($"on a climb it stands on the road there ({At(high, 8, 0, 136, 5).Top:F2}, should be 19.16)", MathF.Abs(At(high, 8, 0, 136, 5).Top - 19.16f) < 0.15f);
        check("what stands on the hill beside it is left out", At(high, 8, 0, 136, 14).High < 0.05f);

        // The first time everything, then nothing until the truck moves on.
        var scene = new Scenery.Scene(wall, wall, ObstacleField.Empty, Vector2.Zero, 260, 1);
        var shapes = new Shapes();
        int steps = 0, most = 0;
        while (steps < 200) { int n = shapes.Step(scene, Vector2.Zero, flat); if (n == 0) break; most = Math.Max(most, n); steps++; }
        var known = shapes.Tiles.ToDictionary(t => t.Key, t => t.Version);
        check($"everything around within {steps} steps of at most {most} squares ({shapes.Tiles.Count})", steps is > 20 and < 50 && most == 3);
        int again = 0;
        for (int i = 1; i <= 12; i++) while (shapes.Step(scene, new(i * 4, 0), flat) is > 0 and var n) again += n;
        check($"driving 48 m on: {again} more, and none that is known is sent twice", again is > 5 and < 60 && shapes.Tiles.All(t => !known.TryGetValue(t.Key, out int v) || v == t.Version));
        check("without a road to stand on it waits", new Shapes().Step(scene, Vector2.Zero, Array.Empty<Vector3>()) == 0);

        // Each page gets what it does not have.
        var tiles = Enumerable.Range(0, 9).Select(i => new Shapes.Tile(i, 0, i + 1, i == 8 ? null : "10.00 AAAA", false)).ToList();
        var has = new Dictionary<(int, int), int>();
        string frame = new VizScene().ToJson();
        int Sent(string? m) => m == null ? 0 : JsonDocument.Parse(m).RootElement.GetProperty("tiles").GetArrayLength();
        int first = Sent(VizServer.With(frame, has, tiles)), second = Sent(VizServer.With(frame, has, tiles)), third = Sent(VizServer.With(frame, has, tiles)), fourth = Sent(VizServer.With(frame, has, tiles));
        check($"a few with each frame, each once, empty ones never ({first}, {second}, {third}, {fourth})", (first, second, third, fourth) == (3, 3, 2, 0));
        tiles[2] = tiles[2] with { Version = 50, Data = null };
        var gone = VizServer.With(frame, has, tiles);
        check("one that turned out empty is taken away on the page", Sent(gone) == 1 && JsonDocument.Parse(gone!).RootElement.GetProperty("tiles")[0].GetProperty("d").ValueKind == JsonValueKind.Null);
        var back = tiles[0]; tiles.RemoveAt(0); VizServer.With(frame, has, tiles); tiles.Add(back);
        check("one that was out of reach is sent again", Sent(VizServer.With(frame, has, tiles)) == 1);

        var stand = new VizScene();
        stand.Stand(new[] { new Box(new(105, 52), new(0, -1), 3, 1.275f), new Box(new(float.NaN, 0), new(0, -1), 3, 1.275f) }, new(100, 10, 50));
        var rig = JsonDocument.Parse(stand.ToJson()).RootElement.GetProperty("rig");
        check("the truck's own outline goes along, from its position", rig.GetArrayLength() == 1 && rig[0][0].GetSingle() == 5 && rig[0][1].GetSingle() == 2 && rig[0].GetArrayLength() == 6);
    }
}
