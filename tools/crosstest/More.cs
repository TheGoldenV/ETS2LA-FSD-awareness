using System.Numerics;
using CrossTraffic;

static class More
{
    public static void Run(Action<string, bool> check, List<RoutePoint> straight, Func<Vector3[], List<RoutePoint>> route)
    {
        Vector3 P(float x, float z) => new(x, 0, z);
        // Roundabout, radius 20, centred 60 m ahead. Right-hand traffic: south -> east -> north -> west.
        Vector3 On(float degrees, float r = 20) => P(2 + r * MathF.Cos(degrees * MathF.PI / 180), -60 + r * MathF.Sin(degrees * MathF.PI / 180));
        var arcs = Enumerable.Range(0, 4).Select(q => Enumerable.Range(0, 11).Select(i => On(90 - q * 90 - i * 9)).ToArray()).ToList();
        Ring ring = Junction.FindRing(arcs)!;
        check($"ring found (radius {ring.Radius:F0})", MathF.Abs(ring.Radius - 20) < 1 && Vector3.Distance(ring.Centre, P(2, -60)) < 1);

        var approach = route(new[] { P(2, 0), P(2, -40), P(14, -44), P(22, -60), P(30, -90) });
        var entering = Junction.Roundabout(approach, ring, 3)!;
        check($"approaching: give way (join {entering.Entry:F0} m)", entering.Verdict == Verdict.EnterRoundabout && entering.Entry is > 30 and < 40);
        check("on it: you have priority", Junction.Roundabout(approach, ring, entering.Entry + 2)!.Verdict == Verdict.InRoundabout);

        // Traffic goes anticlockwise on screen, so at the south entry it arrives from the west (your left).
        Mover Circling(float deg, float speed)
        {
            Vector3 here = On(deg), next = On(deg - 2);
            return new Mover(1, here, Vector3.Normalize(next - here) * speed);
        }
        var fromLeft = Junction.Circulating(ring, entering.Join, new[] { Circling(180, 8) });
        check($"car on the left arrives soon ({fromLeft?.Seconds:F1} s)", fromLeft is { Seconds: < 6 });
        var justPassed = Junction.Circulating(ring, entering.Join, new[] { Circling(20, 8) });
        check($"car that already passed is far away ({justPassed?.Seconds:F1} s)", justPassed is null or { Seconds: > 7 });
        check("car waiting at another entry ignored", Junction.Circulating(ring, entering.Join, new[] { new Mover(2, On(180, 28), P(8, 0)) }) == null);

        var threats = new Dictionary<From, Threat> { [From.Left] = fromLeft!.Value };
        check("brake before joining", Junction.ShouldBrake(entering, threats, 5, 20, 3));
        check("never brake once on it", !Junction.ShouldBrake(entering with { Verdict = Verdict.InRoundabout }, threats, 5, 20, 3));

        var equal = entering with { Verdict = Verdict.Equal };
        check("unmarked priority: no braking for the right", !Junction.ShouldBrake(equal, new Dictionary<From, Threat> { [From.Right] = new(From.Right, 10, 2) }, 5, 20, 3));

        // A road bending right, with a car in the other lane coming round it.
        var bend = route(new[] { P(2, 0), P(2, -40) });
        check("bend: car past the known route is no head-on", Junction.Oncoming(bend, 3, 20, 0, new[] { new Mover(3, P(2, -70), P(0, 20)) }) == null);
        var crossing = new Crossing(30, 60, Turn.Straight, Verdict.GiveWay, 6, 12, P(0, -1));
        check("oncoming ignored when going straight", Junction.CrossThreats(straight, crossing, new[] { new Mover(4, P(-8, -90), P(6, 14)) }).All(t => t.Key != From.Oncoming));
        var curving = new Mover(5, P(-30, -48), P(12, 0), -0.8f); // swinging away before it reaches you
        check("car turning away is not a threat", Junction.CrossThreats(straight, crossing, new[] { curving }).Count == 0);

        var stopped = Junction.Circulating(ring, entering.Join, new[] { new Mover(7, On(100), Vector3.Zero) })!.Value;
        var parked = new Dictionary<From, Threat> { [From.Left] = stopped };
        check("car stopped at your entry: wait at first", stopped.Stopped && Junction.MustWait(entering, parked, 0, 20, entering.Entry - 3, 0));
        check("...then go", !Junction.MustWait(entering, parked, 0, 20, entering.Entry - 3, 3));
        var slowGap = new Dictionary<From, Threat> { [From.Left] = new(From.Left, 40, 4.5f) };
        check("4.5 s gap: not at first", Junction.MustWait(entering, slowGap, 0, 20, entering.Entry - 3, 0));
        check("4.5 s gap: taken after 8 s", !Junction.MustWait(entering, slowGap, 0, 20, entering.Entry - 3, 8));
        var close = new Dictionary<From, Threat> { [From.Left] = new(From.Left, 15, 2f) };
        check("moving car 2 s away: never push", Junction.MustWait(entering, close, 0, 20, entering.Entry - 3, 20));
        var w = new Braking();
        w.Step(0, true, 6, 5, true, false);
        w.Step(1, true, 3, 0, true, false);
        w.Step(6, true, 3, 0, true, false);
        check($"counts the wait ({w.Waited:F0} s)", w.Waited is > 4.9f and < 5.1f);
        w.Step(9, false, 3, 1, true, false);
        check("still counts while pulling away", w.Waited > 7);
        w.Step(10, false, 0, 5, true, false);
        check("reset once moving", w.Waited == 0);

        check("more than 10 m out: never", new Braking().Step(0, true, 11, 5, true, false) == null);
        check("too fast to stop: carry on", new Braking().Step(0, true, 6, 20, true, false) == null);
        check("assists off: nothing", new Braking().Step(0, true, 5, 6, false, false) == null);
        check("no traffic: go", new Braking().Step(0, false, 5, 6, true, false) == null);
        check("eased on", new Braking().Step(0, true, 5, 7, true, false) <= 0.3f);
        var h = new Braking();
        h.Step(0, true, 6, 6, true, false);
        check("keeps holding for a moment when clear", h.Step(0.5, false, 4, 4, true, false) != null);
        check("then lets go", h.Step(2, false, 3, 2, true, false) == null);
        var o = new Braking();
        o.Step(0, true, 6, 6, true, false);
        check("throttle overrides and stays off", o.Step(1, true, 4, 4, true, true) == null && o.Step(2, true, 3, 3, true, false) == null);
        var g = new Braking();
        g.Step(0, true, 6, 5, true, false);
        check("held while stopped at the line", g.Step(5, true, 0.3f, 0, true, false) > 0);
        check("gives up after a minute", g.Step(61, true, 0.3f, 0, true, false) == null);

        // Drive it: brake gives up to 5 m/s2, the creeping throttle about 2 per unit. Traffic all the way in.
        foreach (float kmh in new[] { 8f, 15f, 25f, 30f })
        {
            var sim = new Braking();
            float distance = 25, speed = kmh / 3.6f, started = -99;
            for (double now = 0; now < 18; now += 0.1)
            {
                float? amount = sim.Step(now, true, distance, speed, true, false);
                if (amount != null && started < -90) started = distance;
                if (amount != null) speed = MathF.Max(0, speed - amount.Value * (amount.Value > 0 ? 5f : 2f) * 0.1f);
                distance -= speed * 0.1f;
            }
            float gap = distance + 0.2f; // the line sits 0.2 m short of the other road
            check($"{kmh:F0} km/h: starts {started:F1} m out, stops {gap:F2} m short of the road", started <= 10 && gap is > 0f and <= 1f && speed < 0.1f);
        }

        check("turning right: traffic from the right is no reason to wait",
            !Junction.MustWait(crossing with { Turn = Turn.Right }, new Dictionary<From, Threat> { [From.Right] = new(From.Right, 10, 2) }, 5, 20));
        check("turning right: traffic from the left is",
            Junction.MustWait(crossing with { Turn = Turn.Right }, new Dictionary<From, Threat> { [From.Left] = new(From.Left, 10, 2) }, 5, 20));
        check("light profiles told from barriers", Junction.IsLightProfile("cr_2x2") && !Junction.IsLightProfile("crossing") && !Junction.IsLightProfile("ab_toll"));

        check("sign names read right",
            Signs.Classify("give_road_ro") == SignKind.GiveWay && Signs.Classify("stop_ro") == SignKind.Stop &&
            Signs.Classify("main_road_ro") == SignKind.Priority && Signs.Classify("main_road_end_ro") == SignKind.None &&
            Signs.Classify("al_stop") == SignKind.Stop && Signs.Classify("al_bus_stop") == SignKind.None &&
            Signs.Classify("no_stopping_ro") == SignKind.None && Signs.Classify("no_stop_hu") == SignKind.None);
        check("definition text parsed", Signs.Parse("sign_model : sign.421\n{\n name: \"x\"\n model_desc: \"/model/sign/traffic/ro/give_road_ro.pmd\"\n}").Single() == ("421", SignKind.GiveWay));
        RoadSign At(SignKind kind, float x, float z, float facingZ = -1) => new(kind, P(x, z), P(0, facingZ));
        SignKind Read(params RoadSign[] signs) => Signs.ForApproach(straight, 40, signs);
        check("sign on your right facing you", Read(At(SignKind.GiveWay, 6, -25)) == SignKind.GiveWay);
        check("sign for the other direction ignored", Read(At(SignKind.GiveWay, 6, -25, 1)) == SignKind.None);
        check("sign across the road ignored", Read(At(SignKind.GiveWay, -6, -25)) == SignKind.None);
        check("sign far before the junction ignored", Signs.ForApproach(straight, 100, new[] { At(SignKind.Priority, 6, -15) }) == SignKind.None);
        check("give way beats an earlier priority sign", Read(At(SignKind.Priority, 6, -10), At(SignKind.GiveWay, 6, -35)) == SignKind.GiveWay);
        var unmarked = new Crossing(40, 60, Turn.Left, Verdict.Equal, 10, 12, P(0, -1));
        check("priority sign overrides the file numbers", unmarked.With(SignKind.Priority).Verdict == Verdict.Priority && unmarked.With(SignKind.Stop).Verdict == Verdict.GiveWay && unmarked.With(SignKind.None) == unmarked);
        var ahead = new Dictionary<From, Threat> { [From.Oncoming] = new(From.Oncoming, 20, 2) };
        var fromSide = new Dictionary<From, Threat> { [From.Right] = new(From.Right, 20, 2) };
        check("priority sign: side traffic waits, oncoming still minded on a left turn",
            !Junction.MustWait(unmarked.With(SignKind.Priority), fromSide, 5, 20) && Junction.MustWait(unmarked.With(SignKind.Priority), ahead, 5, 20));

        var st = new Steady();
        bool early = st.Confirmed(0, Verdict.GiveWay, P(0, -50));
        for (double now = 0.1; now < 3.05; now += 0.1) st.Confirmed(now, Verdict.GiveWay, P(0, -50));
        check("junction trusted only after 3 s", !early && st.Confirmed(3.1, Verdict.GiveWay, P(0, -50)));
        check("changed answer starts again", !st.Confirmed(3.2, Verdict.Priority, P(0, -50)));

        var n = new Braking();
        n.Step(0, true, 8, 5, true, false);
        check("stopped short: rolls up to the line", n.Step(2, true, 3, 0, true, false) < 0);
        check("at the line: holds", n.Step(3, true, 0.3f, 0.3f, true, false) > 0);
        n.Step(4, true, 0.3f, 0, true, false);
        check("19 s: still holding", n.Step(21, true, 0.3f, 0, true, false) > 0);
        check("22 s: starts inching", n.Step(25, true, 0.3f, 0, true, false) < 0);
        check("someone passing: stops again", n.Step(25.1, true, 0.1f, 0.5f, true, false, true) > 0);
        check("never faster than a walk", n.Step(25.3, true, -0.5f, 2f, true, false) > 0);
        var q = new Braking();
        q.Step(0, true, 8, 5, true, false);
        check("something just ahead: no rolling up", q.Step(2, true, 3, 0, true, false, true) > 0);
    }
}
