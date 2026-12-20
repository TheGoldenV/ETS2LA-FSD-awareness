using System.Numerics;
using CrossTraffic;

static class First
{
    public static void Run(Action<string, bool> check)
    {
        Vector3 P(float x, float z) => new(x, 0, z);
        var me = new Self(P(0, 0), P(0, -1), 20, 0);
        Body Car(int id, float x, float z, float vz) => new(id, P(x, z), P(0, vz), 0, 4.5f, P(0, 1));
        var lane = LanePath.Follow(new List<Vector3[]> { Enumerable.Range(0, 80).Select(i => P(0, 8 - i * 4)).ToArray() }, P(0, 0), P(0, -1), 220f)!;

        var stopped = Car(2, 0, -50, 0);
        check("stopped car far ahead counts", Aeb.Predict(me, new[] { stopped }, lane) is { Id: 2 });
        check("...not with a car in front of you hiding it", Aeb.Predict(me, new[] { Car(1, 0, -20, -20), stopped }, lane) == null);
        check("...nor with no lane to go by", Aeb.Predict(me, new[] { Car(1, 0, -20, -20), stopped }) == null);
        check("a stopped lead is still braked for", Aeb.Predict(me, new[] { Car(1, 0, -35, 0), stopped }, lane) is { Id: 1 });

        var ring = new Ring(P(0, 0), 20, 1);
        Vector3 join = P(20, 0);
        Mover At(int id, float degrees, float speed, float radius = 20)
        {
            float a = -degrees * MathF.PI / 180f;
            return new Mover(id, P(radius * MathF.Cos(a), radius * MathF.Sin(a)), P(-MathF.Sin(a), MathF.Cos(a)) * speed);
        }
        check("circulating car counts", Junction.Circulating(ring, join, new[] { At(1, 90, 8) }) is { Id: 1 });
        check("...not queued behind a stopped one", Junction.Circulating(ring, join, new[] { At(1, 90, 8), At(2, 50, 0) }) == null);
        check("...a stopped car in the other ring lane does not hide it", Junction.Circulating(ring, join, new[] { At(1, 90, 8, 18), At(2, 50, 0, 22) }) is { Id: 1 });
        check("a car still outside the ring is ignored", Junction.Circulating(ring, join, new[] { At(1, 90, 8, 26) }) == null);
    }
}

static class CalmTests
{
    public static void Run(Action<string, bool> check)
    {
        var none = Array.Empty<System.Numerics.Vector3>();
        var calm = new Calm();
        check("no overtake advice while waiting at a junction", calm.Show(0, 0, none, "Room", 1).Text == "");
        check("shown at road speed", calm.Show(1, 20, none, "Room", 1).Text == "Room");
        check("held through a gap in the data", calm.Show(2, 20, none, "", 0).Text == "Room");
        check("gone after a few seconds", calm.Show(6, 20, none, "", 0).Text == "");
        calm.Show(7, 20, none, "Room", 1);
        check("don't shows at once", calm.Show(7.1, 20, none, "Don't", 2).Level == 2);
        check("good news waits", calm.Show(7.2, 20, none, "Room", 1).Level == 2);
        check("then is believed", calm.Show(9, 20, none, "Room", 1).Level == 1);
        check("a bare tractor passes quicker", RoadHelp.Overtake(20, 12, 6, 20, 16, 25, bobtail: true).Seconds
                                               < RoadHelp.Overtake(20, 12, 6, 20, 16, 25).Seconds - 2f);
    }
}

static class TollTests
{
    // A truck driving up from 80 m with cruise control pushing whenever the helper lets go.
    static (float Stop, double PressedAt, float Hardest, float From) Drive(float speed, float start = 80, float bite = 6)
    {
        var toll = new Toll();
        float away = start, hardest = 0, from = 0; double pressed = -1;
        for (double t = 0; t < 90 && pressed < 0; t += 0.05)
        {
            var (pedal, press) = toll.Step(t, away, 1, 0, speed, true, false);
            if (pedal > 0.05f && from == 0) from = away;
            if (away > 8) hardest = MathF.Max(hardest, pedal);
            float a = pedal > 0 ? -pedal * bite : pedal < 0 ? -pedal * 2f : 0.8f;
            speed = MathF.Max(0, speed + (a - 0.1f) * 0.05f);
            away -= speed * 0.05f;
            if (press) pressed = t;
        }
        return (away, pressed, hardest, from);
    }

    public static void Run(Action<string, bool> check)
    {
        foreach (float kmh in new[] { 15f, 50f, 70f })
        {
            var d = Drive(kmh / 3.6f);
            check($"from {kmh} km/h: reaches the barrier ({d.Stop:F1} m) and presses Enter", d.PressedAt > 0 && d.Stop is > 0f and < 8f);
        }
        check($"50 km/h approach brakes gently ({Drive(50 / 3.6f).Hardest:F2})", Drive(50 / 3.6f).Hardest < 0.35f);
        foreach (float bite in new[] { 4f, 9f })
        {
            var d = Drive(50 / 3.6f, 80, bite);
            check($"weaker or sharper brakes ({bite}): stops {d.Stop:F1} m short and presses", d.PressedAt > 0 && d.Stop is > 0.5f and < 10f);
        }

        var t = new Toll();
        check("far barrier, cruise control's job", t.Step(0, 90, 1, 0, 8, true, false).Pedal == 0);
        check("stopped short: rolls up", t.Step(1, 14, 1, 0, 0, true, false).Pedal < 0);
        check("...but not into a queue", t.Step(1.1, 14, 1, 0, 0, true, false, true).Pedal > 0);
        check("stopped at it: holds and presses Enter", t.Step(5, 4, 1, 0, 0, true, false) is { Pedal: > 0, Press: true });
        check("not twice within a second", !t.Step(5.5, 4, 1, 0, 0, true, false).Press);
        check("not again within two seconds", !t.Step(6.1, 4, 1, 0, 0, true, false).Press);
        check("again after two seconds", t.Step(7.0, 4, 1, 0, 0, true, false).Press);
        check("lifting: no more Enter, still held", t.Step(7.2, 4, 2, 3, 0, true, false) is { Pedal: > 0, Press: false });
        check("counted down: let go", t.Step(10, 4, 2, 0, 0, true, false).Pedal == 0);
        var u = new Toll();
        check("lifting but not counting yet: held", u.Step(0, 4, 2, 0, 0, true, false).Pedal > 0);
        check("open: let go", u.Step(1, 4, 3, 0, 0, true, false).Pedal == 0);
        check("open but arriving at 80 km/h: brakes", new Toll().Step(0, 30, 3, 0, 22, true, false) is { Pedal: > 0.1f, Press: false });
        check("open at 25 km/h: left alone", new Toll().Step(0, 30, 3, 0, 7, true, false).Pedal == 0);
        check("open, far off at 80: not yet", new Toll().Step(0, 170, 3, 0, 22, true, false).Pedal == 0);
        check("closed barrier found late at 88 km/h: firm, not a stab", new Toll().Step(0, 135, 1, 0, 24.4f, true, false).Pedal is > 0.2f and < 0.45f);
        check("closed barrier close at speed: still hard", new Toll().Step(0, 40, 1, 0, 20f, true, false).Pedal >= 0.55f);
        check("open, your throttle: left alone", new Toll().Step(0, 30, 3, 0, 22, true, true).Pedal == 0);
        check("assists off: nothing", u.Step(2, 4, 1, 0, 0, false, false) == (0f, false));
        check("your throttle overrides", u.Step(3, 4, 1, 0, 0, true, true) == (0f, false));
    }
}
