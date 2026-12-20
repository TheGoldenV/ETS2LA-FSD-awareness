using System.Numerics;
using CrossTraffic;

static class LevelTests
{
    public static void Run(Action<string, bool> check)
    {
        // Heading -Z at 89 km/h on a road climbing 10% onto a bridge; a car crosses underneath.
        float Height(float z) => MathF.Min(-z * 0.1f, 7f);
        var climbing = Enumerable.Range(0, 80).Select(i => new Vector3(0, Height(8 - i * 4), 8 - i * 4)).ToArray();
        var flat = climbing.Select(p => p with { Y = 0 }).ToArray();
        LanePath Path(Vector3[] points) => LanePath.Follow(new List<Vector3[]> { points }, new(0, points[2].Y, 0), new(0, 0, -1), 220f)!;
        var me = new Self(new(0, 0, 0), new(0, 0, -1), 24.7f, 0);
        var crossing = new Body(1, new(-30, 0, -50), new(15, 0, 0), 0, 7f, new(1, 0, 0));
        check("a car crossing on the level is seen", Aeb.Predict(me, new[] { crossing }, Path(flat)) is { Id: 1 });
        check("the same car under your bridge is not", Aeb.Predict(me, new[] { crossing }, Path(climbing)) == null);
        check("nor with no lane, while you climb", Aeb.Predict(me with { Climb = 1.5f }, new[] { crossing with { Position = new(-30, 0, -70) } }) == null);

        // The other way round: your road level, theirs dropping away to go under it.
        check("a car diving under your road is not", Aeb.Predict(me, new[] { crossing with { Velocity = new(15, -2.5f, 0) } }, Path(flat)) == null);

        var under = new Body(2, new(0, 0, -100), new(0, 0, -5), 0, 4.5f, new(0, 0, 1));
        check("slow car in line with you on the level: eases off", RoadHelp.Jam(Path(flat), new[] { under }, 24.7f) != null);
        check("slow car in the underpass: left alone", RoadHelp.Jam(Path(climbing), new[] { under }, 24.7f) == null);
        check("...and no emergency brake", Aeb.Predict(me, new[] { under }, Path(climbing)) == null);

        // A road with the middle at x=0: your lanes are x = 2 and 6, heading -Z.
        (Vector3[], Vector3[]) Lane(float x) => (Enumerable.Range(0, 20).Select(i => new Vector3(x, 0, 20 - i * 4)).ToArray(),
                                                  Enumerable.Range(0, 20).Select(i => new Vector3(0, 0, 20 - i * 4)).ToArray());
        var at = new Vector3(2, 0, 0);
        var ahead = new Vector3(0, 0, -1);
        check("two lanes your way: no overtaking strip", RoadHelp.MoreLanesYourWay(new[] { Lane(2), Lane(6), Lane(-2), Lane(-6) }, at, ahead));
        check("one each way: strip as before", !RoadHelp.MoreLanesYourWay(new[] { Lane(2), Lane(-2) }, at, ahead));
        check("one each way, out in the oncoming lane too", !RoadHelp.MoreLanesYourWay(new[] { Lane(2), Lane(-2) }, new(-2, 0, 0), ahead));

        var calm = new Calm();
        var strip = new[] { Vector3.Zero, Vector3.UnitZ };
        calm.Show(0, 20, strip, "Room", 1);
        check("strip gone within a second of losing the traffic", calm.Show(1, 20, strip, "", 0).Slot.Length == 0);
    }
}
