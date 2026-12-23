using System.Numerics;
using Autonomy;

/// <summary>Low bridges and roofs, on made-up roads that go north (z falls) at x 0.</summary>
static class HeadroomTests
{
    static Vector3[] Road(float length = 120f, float climb = 0f, float step = 2f) =>
        Enumerable.Range(0, (int)(length / step) + 1).Select(i => new Vector3(0f, 50f + i * step * climb, -i * step)).ToArray();

    // A beam across the road: its underside is lo above 50.
    static IEnumerable<Column> Beam(float ahead, float lo, float from = -8f, float to = 8f, float thick = 0.6f)
    {
        for (float x = from; x <= to; x += 0.1f) yield return new Column(x, -ahead, 50f + lo, 50f + lo + thick);
    }

    // A flat rectangle over the road (or the road itself).
    static Vector3[] Plate(float from, float to, float y0, float y1, float side = 8f)
    {
        Vector3 a = new(-side, 50f + y0, -from), b = new(side, 50f + y0, -from), c = new(side, 50f + y1, -to), d = new(-side, 50f + y1, -to);
        return new[] { a, b, c, a, c, d };
    }

    static Overhead Roof(params Vector3[][] plates)
    {
        var o = new Overhead();
        foreach (var p in plates) o.Add(Overhead.Flat(p));
        return o;
    }

    static ObstacleField Field(params IEnumerable<Column>[] things) => new(things.SelectMany(t => t));

    static bool Near(float? a, float b, float by = 0.06f) => a is { } v && MathF.Abs(v - b) <= by;

    public static void Run(Action<string, bool> check)
    {
        const float half = 1.275f;
        Ceiling Look(Vector3[] road, float height, ObstacleField field, Overhead? roofs = null, float width = half) => Headroom.Ahead(road, width, height, field, roofs ?? Overhead.Empty);

        var open = Look(Road(), 4f, ObstacleField.Empty);
        check("an open road has no ceiling", open.Lowest == null && open.Hit == null);

        var canopy = Field(Beam(40f, 6f), Beam(55f, 6f));
        var c = Look(Road(), 4f, canopy);
        check("a toll roof at 6 m is seen at its height and distance", Near(c.Lowest?.Clearance, 6f) && Near(c.Lowest?.Ahead, 40f, 0.2f));
        check("and an ordinary trailer is not warned about it", c.Hit == null);

        var bridge = Field(Beam(60f, 4.6f));
        check("a 4 m trailer passes under a 4.6 m bridge", Look(Road(), 4f, bridge).Hit == null);
        var low = Look(Road(), 5.2f, bridge);
        check("a 5.2 m load does not, and is told where", Near(low.Hit?.Ahead, 60f, 0.2f) && Near(low.Hit?.Clearance, 4.6f));
        check("a load that would only just scrape through counts as too high", Look(Road(), 4.55f, bridge).Hit != null && Look(Road(), 4.45f, bridge).Hit == null);

        var two = Look(Road(), 5.2f, Field(Beam(30f, 5f), Beam(80f, 4.5f)));
        check("the first thing it hits and the lowest thing are told apart", Near(two.Hit?.Ahead, 30f, 0.2f) && Near(two.Lowest?.Ahead, 80f, 0.2f) && Near(two.Lowest?.Clearance, 4.5f));

        var side = Field(Beam(50f, 4.3f, 1.8f, 6f));
        check("a low roof beside the lane does not matter to a normal trailer", Look(Road(), 5f, side).Lowest == null);
        check("but it does to a load that is 5 m wide", Look(Road(), 5f, side, null, 2.5f).Hit != null);

        check("a barrier arm at 1 m is not a ceiling", Look(Road(), 4f, Field(Beam(30f, 1f, thick: 0.1f))).Lowest == null);
        check("nor is a wall that stands on the road", Look(Road(), 4f, Field(Beam(30f, 0f, thick: 5f))).Lowest == null);
        check("a bridge far above is of no interest", Look(Road(), 5f, Field(Beam(30f, 14f))).Lowest == null);

        var dip = Look(Road(climb: 0.05f), 4f, Field(Beam(60f, 7f)));
        check("on a climbing road the room is measured from the road below the bridge", Near(dip.Lowest?.Clearance, 4f, 0.1f) && dip.Hit != null);

        // A roof without an edge in the way: only its flat underside.
        var hall = Look(Road(), 5f, ObstacleField.Empty, Roof(Plate(40f, 70f, 4.7f, 4.7f)));
        check("a roof is found by its flat underside alone", Near(hall.Hit?.Ahead, 40f, 0.1f) && Near(hall.Hit?.Clearance, 4.7f));
        check("without its underside such a roof would be missed", Look(Road(), 5f, ObstacleField.Empty).Hit == null);
        var sinks = Look(Road(), 4f, ObstacleField.Empty, Roof(Plate(20f, 100f, 6f, 4.4f)));
        check("under a sloping ceiling the lowest spot is found, not the corner of a triangle", Near(sinks.Lowest?.Clearance, 4.4f) && Near(sinks.Lowest?.Ahead, 100f, 0.1f));
        var strip = Look(Road(60f), 4f, ObstacleField.Empty, Roof(Plate(20f, 100f, 6f, 4.4f)));
        check("and only as far as the path goes", Near(strip.Lowest?.Clearance, 5.2f) && Near(strip.Lowest?.Ahead, 60f, 0.1f));

        check("the road itself is not a ceiling", Look(Road(), 5f, ObstacleField.Empty, Roof(Plate(0f, 120f, 0f, 0f))).Lowest == null);
        var wedge = Look(Road(), 5f, ObstacleField.Empty, Roof(Plate(20f, 60f, 8f, 0f)));
        check("a roof that slopes down to the road is hit where it gets too low, not at its beginning", Near(wedge.Hit?.Ahead, 34.5f, 2f) && wedge.Lowest!.Clearance >= Headroom.From);
        check("a plate over the next lane only is not above this one", Look(Road(), 5f, ObstacleField.Empty, Roof(Plate(20f, 60f, 4f, 4f).Select(v => v + new Vector3(12f, 0f, 0f)).ToArray())).Lowest == null);

        var wall = new[] { new Vector3(0, 0, 0), new Vector3(0, 5, 0), new Vector3(0, 0, 5) };
        check("steep faces are left to the obstacle field", Overhead.Flat(wall).Length == 0 && Overhead.Flat(Plate(0f, 10f, 5f, 5f)).Length == 6);

        // The same bridge on a road that turns the other way: nothing depends on the compass.
        var turned = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 0.7f);
        Vector3 T(Vector3 v) => Vector3.Transform(v, turned);
        var round = Look(Road().Select(T).ToArray(), 5f, ObstacleField.Empty, Roof(Plate(40f, 70f, 4.7f, 4.7f).Select(T).ToArray()));
        check("it works in any direction", Near(round.Hit?.Ahead, 40f, 0.2f) && Near(round.Hit?.Clearance, 4.7f));

        check("no path, one point or points on top of each other are harmless", Look(Array.Empty<Vector3>(), 4f, canopy).Lowest == null
            && Look(new[] { Vector3.Zero }, 4f, canopy).Lowest == null && Look(new[] { new Vector3(0f, 50f, -40f), new Vector3(0f, 50f, -40f) }, 4f, canopy).Lowest == null);
        var broken = new Overhead();
        broken.Add(new Vector3(0, 0, 0), new Vector3(1e9f, 0, 0), new Vector3(0, 0, 1e9f));
        broken.Add(new Vector3(float.NaN, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, 1));
        check("broken triangles are dropped", broken.Count == 0);
    }
}
