using System.Numerics;
using Autonomy;

public static class WallsTests
{
    static Solid Wall(float x0, float x1, float z, string file = "/dlc/direction_blocker_dlc.pmd", float lo = 0f, float hi = 2.4f)
    {
        var c = new List<Column>();
        for (float x = x0; x <= x1; x += 0.1f) c.Add(new(x, z, lo, hi));
        return new Solid("buildings", file, 1, new((x0 + x1) / 2, 0, z), false, c.ToArray(), new(x0, z), new(x1, z));
    }

    static Vector3[] Road(float x, float y = 0f) => Enumerable.Range(0, 20).Select(i => new Vector3(x, y, -10f * i)).ToArray();

    public static void Run(Action<string, bool> check)
    {
        var walls = new Walls([Wall(-4, 4, -83.3f)]);
        check($"a wall across the road: {walls.Across(Road(0)):F1} m on", walls.Across(Road(0)) is > 82f and < 84f);
        check("the lane beside it is open", walls.Across(Road(6)) == null);
        check("a wall along the road is not across it", new Walls([Wall(2, 2.2f, -20), Wall(2, 2.2f, -50)]).Across(Road(0)) == null);
        check("a road over it is open", walls.Across(Road(0, 8)) == null);
        check("further on than asked", walls.Across(Road(0), 60f) == null);
        check("none around", Walls.None.Across(Road(0)) == null && !Walls.None.Closes(Road(0)));
        var lane = Road(0);
        check("a lane is remembered", walls.Closes(lane) && walls.Closes(lane) && !walls.Closes(Road(6)));
        check("which objects count", Walls.Is(Wall(0, 1, 0)) && Walls.Is(Wall(0, 1, 0, "/model/wall/invisible_low.pmd")) && !Walls.Is(Wall(0, 1, 0, "/model/wall/construction/conc_barrier.pmd")));
    }
}
