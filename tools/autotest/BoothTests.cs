using System.Numerics;
using Autonomy;

// The border post where the scan put the canopy's posts into the lane (23 Dec 07:28). Needs the game's files; says so without them.
public static class GameFolder
{
    /// <summary>Where the game is. Somewhere else: set ETS2_GAME.</summary>
    public static readonly string Path = new[] { Environment.GetEnvironmentVariable("ETS2_GAME") ?? "",
        "Z:/Program Files/Steam/steamapps/common/Euro Truck Simulator 2", "C:/Program Files (x86)/Steam/steamapps/common/Euro Truck Simulator 2" }
        .FirstOrDefault(Directory.Exists) ?? "";
}

public static class BoothTests
{
    public static void Run(Action<string, bool> check)
    {
        string game = GameFolder.Path;
        if (!Directory.Exists(game)) { check("border post: SKIPPED, the game's files are not here", true); return; }
        using var files = SceneFiles.Open(game, null);
        var loader = new SceneLoader(files);
        Vector2 centre = new(-7420.5f, 26615.7f);
        var solids = loader.Solids(centre, 45f).Where(s => !s.Loose).ToList();
        var posts = solids.Where(s => s.File.Contains("parking_roof_01_ibe")).ToList();
        check($"two canopies over the island ({posts.Count})", posts.Count == 2);

        // Where a photo shows them: under the middle and 8.1 m either side of it along the roof, on the striped kerb. In pairs.
        foreach (var roof in posts)
        {
            Vector2 middle = Vector2.Distance(new(roof.At.X, roof.At.Z), new(-7429.2f, 26623.05f)) < 12f ? new(-7429.2f, 26623.05f) : new(-7411.75f, 26608.3f);
            var along = Vector2.Normalize(new Vector2(13.445f, 15.871f));
            var far = roof.Columns.Where(c => ObstacleField.Blocks(c, 59f)).Select(c => MathF.Abs(Vector2.Dot(new Vector2(c.X, c.Z) - middle, along))).Where(d => d > 1.5f).ToList();
            check($"its outer posts stand 8.1 m from its middle ({(far.Count == 0 ? 0 : far.Average()):F1} m; 6.6 in the lane before)", far.Count > 0 && far.All(d => d is > 7.7f and < 8.6f));
        }

        // The way the truck really took: nothing solid where it was. It squeezed past the first post with a hand's breadth or less
        // (and stood there for a second), so without the mirrors, and the recording is only good to a few centimetres.
        (float X, float Z, float FX, float FZ)[] way =
        {
            (-7433.23f, 26632.96f, 0.88f, -0.47f), (-7431.10f, 26632.51f, 0.92f, -0.40f), (-7428.77f, 26631.32f, 0.91f, -0.42f), (-7427.05f, 26629.66f, 0.85f, -0.52f),
            (-7426.26f, 26628.62f, 0.81f, -0.58f), (-7425.10f, 26627.60f, 0.80f, -0.60f), (-7424.20f, 26626.84f, 0.79f, -0.61f), (-7422.40f, 26625.30f, 0.78f, -0.62f),
        };
        var field = ObstacleField.Join(posts.Select(s => s.Columns).ToList());
        int through = way.Count(p => { var f = Vector2.Normalize(new Vector2(p.FX, p.FZ)); return field.Hits(new Box(new Vector2(p.X, p.Z) - f * 1.6f, f, 2.8f, 1.05f), 59f); });
        check($"the truck drove past them, not through them ({through} of {way.Length} places blocked)", through == 0);
    }
}
