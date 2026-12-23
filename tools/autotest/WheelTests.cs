using System.Numerics;
using Autonomy;

public static class WheelTests
{
    public static void Run(Action<string, bool> check)
    {
        var w = new Wheel();
        check("nobody has it: anyone may", w.Take(Hand.LaneKeep, 0) && w.Now(0.1) == Hand.LaneKeep);
        check("a stronger one takes it over", w.Take(Hand.TightFit, 0.1) && w.Now(0.1) == Hand.TightFit);
        check("a weaker one may not, and is told so", !w.Take(Hand.TollGuide, 0.2) && w.Above(Hand.TollGuide, 0.2) && !w.Above(Hand.Swerve, 0.2));
        check("a weaker one letting go does not touch it", !w.Leave(Hand.TollGuide, 0.2) && w.Now(0.2) == Hand.TightFit);
        check("silent for a moment: free again", w.Take(Hand.LaneKeep, 0.1 + Wheel.Hold + 0.01));
        w.Take(Hand.Swerve, 1);
        check("let go: free at once", w.Leave(Hand.Swerve, 1.01) && w.Take(Hand.LaneKeep, 1.02));
        w.Take(Hand.TightFit, 2);
        check("two missed ticks do not lose it", !w.Take(Hand.LaneKeep, 2.3));
    }
}

public static class LightPickerTests
{
    public static void Run(Action<string, bool> check)
    {
        // North on x = 0. At each junction your light on the right, green, and the crossing road's a little nearer, red.
        LightSeen[] At(float z, int n, Vector2 mine, LightPhase phase = LightPhase.Green) =>
        [
            new(n, new(4, 3, z), mine, phase, 5), new(n + 1, new(-4, 3, z + 3), new(-mine.Y, mine.X), phase == LightPhase.Green ? LightPhase.Red : LightPhase.Green, 5),
        ];
        foreach (var (name, axis) in new[] { ("Z", new Vector2(0, 1)), ("X", new Vector2(1, 0)) })
        {
            var p = new LightPicker();
            int wrong = 0, said = 0;
            for (int j = 0; j < 6; j++)
                for (float z = 80; z > -10; z -= 1)
                {
                    var r = p.Step(At(-100f * j, j * 10 + 1, axis), new(0, 0, -100f * j + z), new(0, -1), 12f);
                    if (r is { } l) { said++; if (l.Light.Id != j * 10 + 1) wrong++; }
                    else if (j > 3 && z > 5) wrong++;
                }
            check($"lights turned along their {name} axis: sure after three, then always your own", p.Sure && wrong == 0 && said > 100);
        }
        var q = new LightPicker();
        for (int j = 0; j < 8; j++)
            for (float z = 80; z > -10; z -= 1) q.Step(At(-100f * j, j * 10 + 1, new(0, 1), LightPhase.Red), new(0, 0, -100f * j + z), new(0, -1), 0.5f);
        check("nothing learnt while creeping or on red", !q.Sure);
    }
}
