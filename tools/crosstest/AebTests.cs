using System.Numerics;
using CrossTraffic;

static class AebTests
{
    public static void Run(Action<string, bool> check)
    {
        Vector3 P(float x, float z) => new(x, 0, z);
        Self Me(float speed, float turn = 0) => new(P(0, 0), P(0, -1), speed, turn);     // heading north
        Body Car(float x, float z, float vx, float vz) => new(1, P(x, z), P(vx, vz), 0, 4.5f, vx == 0 && vz == 0 ? P(0, 1) : P(vx, vz));

        check("stopped car in your lane", Aeb.Predict(Me(15), new[] { Car(0, -30, 0, 0) }) is { Seconds: > 1.5f and < 2.1f });
        check("oncoming in the next lane passes", Aeb.Predict(Me(20), new[] { Car(-4.5f, -80, 0, 20) }) == null);
        check("parked car beside the lane passes", Aeb.Predict(Me(15), new[] { Car(3.5f, -30, 0, 0) }) == null);
        check("car ahead at your speed passes", Aeb.Predict(Me(20), new[] { Car(0, -25, 0, -20) }) == null);
        check("car crossing into you", Aeb.Predict(Me(10), new[] { Car(-20, -22, 10, 0) }) is { Seconds: < 2.5f });
        check("car crossing well ahead passes", Aeb.Predict(Me(10), new[] { Car(-5, -40, 15, 0) }) == null);
        check("turning left into oncoming", Aeb.Predict(Me(6, -0.35f), new[] { Car(-4.5f, -30, 0, 12) }) != null);
        check("same car, driving straight: no", Aeb.Predict(Me(6), new[] { Car(-4.5f, -30, 0, 12) }) == null);
        check("car behind ignored", Aeb.Predict(Me(10), new[] { Car(0, 12, 0, -25) }) == null);
        check("oncoming on your left reported", Aeb.OncomingOnLeft(Me(8), new[] { Car(-4.5f, -60, 0, 14) }) is { Seconds: < 4 });
        check("...not on your right, not going your way", Aeb.OncomingOnLeft(Me(8), new[] { Car(4.5f, -60, 0, 14), Car(-4.5f, -60, 0, -14) }) == null);

        var a = new Aeb();
        check("first sighting: nothing yet", a.Step(0, new Hit(1, 1f), 15, false) == (false, 0f));
        check("confirmed and close: brake", a.Step(0.45, new Hit(1, 1f), 15, false) is { Warn: true, Brake: > 0.7f });
        check("keeps braking through a dropout", a.Step(0.65, null, 10, false).Brake > 0);
        check("lets go when clear", a.Step(1.5, null, 8, false) == (false, 0f));
        var w = new Aeb();
        w.Step(0, new Hit(1, 3f), 15, false);
        check("further off: warn only", w.Step(0.45, new Hit(1, 3f), 15, false) is { Warn: true, Brake: 0 });
        var slow = new Aeb();
        slow.Step(0, new Hit(1, 1f), 2, false);
        check("parking speed: left to you", slow.Step(0.45, new Hit(1, 1f), 2, false) == (false, 0f));
        var k = new Aeb();
        k.Step(0, new Hit(1, 1f), 15, false); k.Step(0.45, new Hit(1, 1f), 15, false);
        check("full throttle overrides", k.Step(0.55, new Hit(1, 1f), 15, true).Brake == 0 && k.Step(1, new Hit(1, 1f), 15, false).Brake == 0);
        var q = new Aeb();
        q.Step(0, new Hit(1, 2.3f, 4.1f), 5, false);
        check("queue at the lights, closing slowly: no warning", q.Step(0.45, new Hit(1, 2.3f, 4.1f), 5, false) == (false, 0f));
        var fast = new Aeb();
        fast.Step(0, new Hit(1, 2.3f, 17f), 36, false);
        check("closing fast on the motorway: warns", fast.Step(0.45, new Hit(1, 2.3f, 17f), 36, false).Warn);
        var near = new Aeb();
        near.Step(0, new Hit(1, 1f, 4f), 5, false);
        check("slow but very close: still brakes", near.Step(0.45, new Hit(1, 1f, 4f), 5, false).Brake > 0f);

        // A left-hand bend of 250 m radius: your lane, the next one over, and the far side of a barrier.
        const float R = 250f;
        Vector3 On(float along, float side) { float a = along / R, r = R + side; return P(R * -1 + r * MathF.Cos(a), -r * MathF.Sin(a)); }
        Vector2 Way(float along) { float a = along / R; return new(-MathF.Sin(a), -MathF.Cos(a)); }
        Vector3[] LaneAt(float side, float from, float to) => Enumerable.Range(0, 21).Select(i => On(from + (to - from) * i / 20f, side)).ToArray();
        var lanes = new List<Vector3[]>();
        foreach (float side in new[] { 0f, -4.5f, -13f })
        {
            lanes.Add(LaneAt(side, -20, 60));
            lanes.Add(LaneAt(side, 120, 60).ToArray()); // next piece stored the other way round
            lanes.Add(LaneAt(side, 120, 200));
        }
        Body There(float along, float side, float speed, bool oncoming = false)
        {
            Vector2 v = Way(along) * (oncoming ? -1 : 1);
            return new(1, On(along, side), P(v.X * speed, v.Y * speed), 0, 4.5f, P(v.X, v.Y));
        }
        LanePath? lane = LanePath.Follow(lanes, P(0, 0), P(0, -1), 160);
        check("lane followed through the pieces", lane != null && lane.Locate(On(150, 0)) is var (al, sd, _) && al is > 145 and < 155 && MathF.Abs(sd) < 0.5f);
        check("far side of the barrier ignored", Aeb.Predict(Me(38), new[] { There(90, -13, 30, true) }, lane) == null);
        check("oncoming in the next lane ignored", Aeb.Predict(Me(25), new[] { There(60, -4.5f, 25, true) }, lane) == null);
        check("slower truck in the next lane ignored", Aeb.Predict(Me(38), new[] { There(40, -4.5f, 22) }, lane) == null);
        check("stopped car in your lane, round the bend", Aeb.Predict(Me(30), new[] { There(70, 0, 0) }, lane) is { Seconds: > 2f and < 2.5f });
        check("slower truck in your lane", Aeb.Predict(Me(30), new[] { There(30, 0, 15) }, lane) is { Seconds: < 2f, Closing: > 14f });
        check("oncoming in your lane", Aeb.Predict(Me(25), new[] { There(80, 0, 20, true) }, lane) != null);
        check("car crossing still counts", Aeb.Predict(Me(10), new[] { Car(-20, -22, 10, 0) }, lane) != null);
        check("straddling the line: no lane", LanePath.Follow(lanes, P(-2.2f, 0), P(0, -1), 160) == null);
        check("angled across: no lane", LanePath.Follow(lanes, P(0, 0), P(-0.5f, -0.87f), 160) == null);
        check("left blinker at speed ignores the far side", Aeb.OncomingOnLeft(Me(30), new[] { There(90, -13, 30, true) }, lane) == null);
        check("...but sees the next lane", Aeb.OncomingOnLeft(Me(25), new[] { There(90, -4.5f, 25, true) }, lane) != null);

        var creep = new Aeb();
        creep.Step(0, new Hit(1, 1.15f, 4), 25, false);
        check("closing slowly and close: warn, no brake yet", creep.Step(0.45, new Hit(1, 1.15f, 4), 25, false) is { Warn: true, Brake: 0 });

        // Their road bends off before it reaches you; driving straight on they would hit.
        var away = new List<Vector3[]> { new[] { P(0, -60), P(0, -52), P(-3, -46), P(-8, -42), P(-20, -38), P(-40, -37) } };
        var coming = new Body(1, P(0, -60), P(0, 12), 0, 4.5f, P(0, 1));
        check("straight on, it would hit", Aeb.Predict(Me(10), new[] { coming }) != null);
        check("their road curves away: ignored", Aeb.Predict(Me(10), new[] { coming }, null, b => LanePath.Follow(away, b.Position, P(0, 1), 120)) == null);
        // A road joining at 25 degrees, with a vehicle on it about to meet you.
        var joining = new List<Vector3[]> { new[] { P(12, -4), P(0, -30), P(0, -80) } };
        var joiner = new Body(1, P(12, -4), P(-4.2f, -9.1f), 0, 4.5f, P(-4.2f, -9.1f));
        var straight = LanePath.Follow(lanes: new List<Vector3[]> { new[] { P(0, 0), P(0, -200) } }, P(0, 0), P(0, -1), 160);
        check("vehicle joining at an angle counts", Aeb.Predict(Me(10), new[] { joiner }, straight, b => LanePath.Follow(joining, b.Position, Vector3.Normalize(b.Velocity), 120)) != null);
        var staged = new Aeb();
        staged.Step(0, new Hit(1, 2.2f, 20), 20, false);
        check("warns first", staged.Step(0.45, new Hit(1, 2.2f, 20), 20, false) is { Warn: true, Brake: 0 });
        // After its own stop it keeps you stopped behind a car that is still standing there.
        var parked = new Body(7, P(0, -7), P(0, 0), 0, 4.5f, P(0, 1));
        check("stopped car 7 m ahead counts", Aeb.StoppedAhead(Me(0), new[] { parked }, null));
        check("stopped car 30 m ahead does not", !Aeb.StoppedAhead(Me(0), new[] { parked with { Position = P(0, -30) } }, null));
        check("stopped car in the next lane does not", !Aeb.StoppedAhead(Me(0), new[] { parked with { Position = P(3.6f, -7) } }, null));
        check("moving car does not", !Aeb.StoppedAhead(Me(0), new[] { parked with { Velocity = P(0, -4) } }, null));
        var stay = new Aeb();
        check("no hold without its own stop", !stay.Hold(0, 0, true, false));
        check("holds after its stop", stay.Hold(0.5f, 0.8f, true, false));
        check("keeps holding with cruise pushing", stay.Hold(0, 0, true, false));
        check("lets go when the car moves off", !stay.Hold(0, 0, false, false));
        check("stays let go", !stay.Hold(0, 0, true, false));
        stay.Hold(0.5f, 0.8f, true, false);
        check("kickdown lets go", !stay.Hold(0, 0, true, true));
        check("then brakes gently", staged.Step(1.3, new Hit(1, 1.9f, 20), 20, false) is { Brake: > 0.3f and < 0.5f });
        check("hard when very close", staged.Step(1.5, new Hit(1, 0.9f, 20), 20, false).Brake == 1f);

        var road = LanePath.Follow(new List<Vector3[]> { new[] { P(0, 0), P(0, -250) } }, P(0, 0), P(0, -1), 220)!;
        check("stopped car far off: ease off early", RoadHelp.Jam(road, new[] { Car(0, -150, 0, 0) }, 22) is { Brake: > 0.1f and <= 0.35f });
        check("next lane or same pace: leave it", RoadHelp.Jam(road, new[] { Car(4.5f, -150, 0, 0), Car(0, -100, 0, -22) }, 22) == null);
        // 127 km/h, a slow vehicle 182 m off with another at 68 km/h in between (the recorded case).
        check("beyond the vehicle ahead: not yours", RoadHelp.Jam(road, new[] { Car(0, -60, 0, -19), Car(0, -140, 0, 0) }, 28.6f) == null);
        check("slow one 182 m off: no brake", RoadHelp.Jam(road, new[] { Car(0, -185, 0, -10) }, 35) == null);
        check("gaining gently on the one ahead: cruise control's job", RoadHelp.Jam(road, new[] { Car(0, -56, 0, -19) }, 28.6f) == null);
        check("stopped right ahead of you: still eases", RoadHelp.Jam(road, new[] { Car(0, -100, 0, 0), Car(0, -150, 0, -20) }, 25) != null);
        var ramp = new List<Vector3[]> { new[] { P(10, -20), P(0, -70), P(0, -200) } };
        Body onRamp = new(1, P(10, -20), P(-3.9f, -19.6f), 0, 4.5f, P(-3.9f, -19.6f));
        LanePath? Ramp(Body b) => LanePath.Follow(ramp, b.Position, Vector3.Normalize(b.Velocity), 120);
        check("vehicle arriving as you do: let it in", RoadHelp.MergingIn(road, P(0, 0), P(0, -1), new[] { onRamp }, Ramp, 20, 18) != null);
        check("one that will be well ahead: no", RoadHelp.MergingIn(road, P(0, 0), P(0, -1), new[] { onRamp }, Ramp, 8, 18) == null);
        check("passing a slower truck", RoadHelp.Overtake(20, 18, 18, 20, 15, 25) is { Possible: true, Seconds: > 7 and < 14 });
        check("nearly your speed: not possible", !RoadHelp.Overtake(20, 18, 18, 24, 24, 25).Possible);

        // A two-way road heading north: your lane at x=0, the other at x=-4.5, the middle between.
        Vector3[] Up(float x) => Enumerable.Range(0, 11).Select(i => P(x, 20 - i * 10)).ToArray();
        var twoWay = new[] { (Up(0), Up(-2.25f)), (Up(-4.5f), Up(-2.25f)) };
        check("in your lane: not over", RoadHelp.OverLine(twoWay, P(0, 0), P(0, -1)) is { Left: > -0.1f and < 0.1f });
        check("half over: 2 m and more", RoadHelp.OverLine(twoWay, P(-2.3f, 0), P(0, -1)) is { Left: >= 2f });
        check("right over in the other lane, still measured from yours", RoadHelp.OverLine(twoWay, P(-4.5f, 0), P(0, -1)) is { Left: > 4.4f });
        check("heading south the other lane is yours", RoadHelp.OverLine(twoWay, P(-4.5f, -40), P(0, 1)) is { Left: > -0.1f and < 0.1f });
        check("oncoming on its own side: quiet", RoadHelp.KeepsToItsSide(Car(-4.5f, -60, 0, 20), road, P(0, -1)));
        check("oncoming in your lane: not quiet", !RoadHelp.KeepsToItsSide(Car(0, -60, 0, 20), road, P(0, -1)));
        check("same direction: not quiet", !RoadHelp.KeepsToItsSide(Car(0, -60, 0, -15), road, P(0, -1)));

        var line = new[] { new Ahead(15, 31, 18), new Ahead(45, 61, 18), new Ahead(120, 136, 18) };
        var open = RoadHelp.FindGap(line, 18, 20, 25, float.MaxValue, 0);
        check("skips the space too short for you", open is { Safe: true, From: 61 });
        check("oncoming far enough: go", RoadHelp.FindGap(line, 18, 20, 25, 2000, 22) is { Safe: true });
        check("oncoming too close: don't", RoadHelp.FindGap(line, 18, 20, 25, 300, 22) is { Safe: false, Meet: < 8 });
        check("nothing near to pass", RoadHelp.FindGap(new[] { new Ahead(120, 136, 18) }, 18, 20, 25, float.MaxValue, 0) == null);

        // Two-lane roundabout, anticlockwise, you on a 24 m circle turning left. Another car 5.5 m inside or outside.
        Self circling = new(P(0, 0), P(0, -1), 6, -6f / 24);
        Body Beside(float radius, float ahead, float speed)
        {
            float a = ahead / 24f;
            var at = P(-24 + radius * MathF.Cos(a), -radius * MathF.Sin(a));
            var v = P(-MathF.Sin(a) * speed, -MathF.Cos(a) * speed);
            return new(1, at, v, -speed / radius, 4.5f, v);
        }
        foreach (float radius in new[] { 19.5f, 28.5f })
            foreach (float ahead in new[] { 3f, 8f, 12f })
                check($"parallel car on the roundabout ({radius} m circle, {ahead} m ahead): no braking",
                      Aeb.Predict(circling, new[] { Beside(radius, ahead, 7) }) == null);
        check("one stopped ahead in your own circle still counts", Aeb.Predict(circling, new[] { Beside(24, 10, 0) }) != null);
        check("pulling away side by side: no", Aeb.Predict(Me(3), new[] { Car(3.5f, -4, 0, -5) }) == null);
        check("one cutting across into you still counts", Aeb.Predict(Me(8), new[] { Car(5, -10, -3, -4) }) != null);
    }
}
