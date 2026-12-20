using BlindSpotBeeper;
using CrossTraffic;

static class Dec11Tests
{
    public static void Run(Action<string, bool> check)
    {
        // Barrier closed with the countdown stuck at 3.0 s, as the game reported it on 11 Dec.
        check("barrier closed, countdown stuck at 3 s: presses Enter", new Toll().Step(5, 5, 1, 3f, 0, true, false).Press);
        check("barrier closing, 1 s to go: waits", !new Toll().Step(5, 5, 0, 1f, 0, true, false).Press);
        check("barrier lifting: no press", !new Toll().Step(5, 5, 2, 3f, 0, true, false).Press);

        // Tags: + then - 2.3 s later is a correction; Enter 6 s after that stands.
        Mark M(double t, string k) => new(t, "", k, k);
        var s = new Saved(Array.Empty<object>(), new[] { M(0, "manual-speed"), M(2.3, "manual-steering") }, Array.Empty<Mark>());
        check($"tags: quick second press wins ({s.Kind})", s.Kind == "manual-steering");
        s = new Saved(Array.Empty<object>(), new[] { M(0, "manual-speed"), M(2.3, "manual-steering"), M(8.5, "manual-route") }, Array.Empty<Mark>());
        check($"tags: a later press stands too ({s.Kind})", s.Kind == "manual-steering+route");
        s = new Saved(Array.Empty<object>(), new[] { M(0, "crash"), M(3, "manual-speed") }, Array.Empty<Mark>());
        check($"tags: named after your tag over a crash ({s.Kind})", s.Kind == "manual-speed");

        // Blind spot hold lets go after 15 km/h lost, and not again for this indication.
        var h = new HoldLogic();
        check("hold: starts", h.Step(0, 1, true, false, _ => true).Result == HoldResult.Start);
        check("hold: 10 km/h lost, still holding", h.Step(1, 1, true, false, _ => true, slowed: 10).Result == HoldResult.Nothing && h.HeldSide == 1);
        check("hold: 16 km/h lost, lets go", h.Step(2, 1, true, false, _ => true, slowed: 16).Result == HoldResult.Slowed);
        check("hold: not again this indication", h.Step(2.5, 1, true, false, _ => true).Result == HoldResult.Nothing && h.HeldSide == 0);
    }
}

static class InchTests
{
    public static void Run(Action<string, bool> check)
    {
        var t = new Toll();
        double now = 0;
        float away = 5f;
        bool pressed = t.Step(now, away, 1, 3f, 0, true, false).Press;
        check("inch: stopped at 5 m, presses Enter", pressed);
        now = 2.1; t.Step(now, away, 1, 3f, 0, true, false);
        now = 2.7; var r = t.Step(now, away, 1, 3f, 0, true, false);
        check($"inch: nothing happened: next stop 1.5 m closer ({t.StopAt})", t.StopAt == 3.5f);
        r = t.Step(now + 0.1, away, 1, 3f, 0, true, false);
        check($"inch: rolls forward ({r.Pedal:F2})", r.Pedal < 0);
        // Arrive at each new spot, press, wait, and go again, down to the farthest.
        for (int i = 0; i < 10; i++)
        {
            away = t.StopAt;
            now += 1; t.Step(now, away, 1, 3f, 0, true, false);
            now += 2.1; t.Step(now, away, 1, 3f, 0, true, false);
            now += 0.6; t.Step(now, away, 1, 3f, 0, true, false);
        }
        check($"inch: stops going at {Toll.Farthest} m past the barrier ({t.StopAt})", t.StopAt == Toll.Farthest);
        r = t.Step(now + 0.1, Toll.Farthest, 1, 3f, 0, true, false);
        check($"inch: holds there ({r.Pedal:F2})", r.Pedal > 0);
        var l = t.Step(now + 0.5, Toll.Farthest, 3, 0f, 0, true, false);
        check("inch: barrier up: lets go", l.Pedal == 0 && t.StopAt == 5f);
        var q = new Toll();
        q.Step(0, 5, 1, 3f, 0, true, false, queued: true); q.Step(3, 5, 1, 3f, 0, true, false, queued: true);
        check("inch: vehicle just ahead: does not inch", q.StopAt == 5f);

        var h = new BlindSpotBeeper.TwoWayMath.Horizon();
        h.Load(Enumerable.Range(0, 20).Select(i => 300f + i));
        check($"two-way: sightings loaded after a restart ({h.Count})", h.Count == 20 && h.Value() is > 290f);
    }
}

static class FlickerTests
{
    public static void Run(Action<string, bool> check)
    {
        // 80 km/h set in a 50 (13.9 m/s): wrong lane, the limit goes 0, -1, 0, -1. Each change ETS2LA sets 20 km/h.
        var g = new LimitGuard();
        g.Step(0, 13.9f, 22.2f, 22.2f);
        check("flicker: limit gone: 80 put back", g.Step(1, 0f, 5.56f, 5.56f) is { Desired: > 22f });
        g.Step(2, 0f, 22.2f, 22.2f);
        check("flicker: -1 twenty seconds later: put back again", g.Step(22, -1.1f, 5.56f, 5.56f) is { Desired: > 22f });
        check("flicker: you set 60 yourself later: left alone", g.Step(30, 0f, 16.7f, 22.2f) == null);
        check("flicker: limit back: left alone", g.Step(31, 13.9f, 16.7f, 16.7f) == null);
    }
}

static class WhyOffTests
{
    public static void Run(Action<string, bool> check)
    {
        // 11 Dec 19:23: route gone 26 s after a toll, green line there, FSD on: it must follow it now.
        var k = new LaneKeep();
        var r = k.Step(new KeepView(1, true, true, false, 26, 16, 0.2f, 0, 0f, 200, 0, -0.16f));
        check("lanekeep: route gone 26 s, lane known: follows it", r.Steer != null && k.Now == LaneKeep.State.On);
        // And when it will not, the diary says why, once.
        var q = new LaneKeep();
        var first = q.Step(new KeepView(1, true, true, false, 5, 16, 0, 0, 0f, 3, 0, -0.16f));
        var second = q.Step(new KeepView(1.1, true, true, false, 5.1, 16, 0, 0, 0f, 3, 0, -0.16f));
        check($"lanekeep: no lane under you: says why once ({first.Note})", first.Note?.Contains("lane known") == true && second.Note == null);
    }
}

static class Dec12Tests
{
    public static void Run(Action<string, bool> check)
    {
        // 12 Dec 12:11: you floor it, let go, and 6 s later a closed barrier is 14 m ahead at 31 km/h: it must brake.
        var t = new Toll();
        t.Step(0, 40f, 1, 3f, 8.6f, true, true);              // pressing
        var (pedal, _) = t.Step(6, 14.4f, 1, 3f, 8.6f, true, false);
        check($"toll: braked 6 s after the throttle was released ({pedal:F2})", pedal > 0.2f);
        // While it is held it stays out of the way.
        var u = new Toll();
        u.Step(0, 14f, 1, 3f, 8.6f, true, true);
        var (held, _) = u.Step(0.5, 12f, 1, 3f, 8.6f, true, true);
        check("toll: no braking while you hold the throttle", held == 0f);
    }
}

static class HoldAtLineTests
{
    public static void Run(Action<string, bool> check)
    {
        // Stopped at the line, the way looks clear for 2 s, then a car shows again: still holding, no nosing out.
        var b = new Braking();
        double t = 0;
        for (; t < 3; t += 0.2) b.Step(t, true, 0.7f, t < 0.5 ? 2f : 0f, true, false);
        float? r = null;
        for (; t < 5; t += 0.2) r = b.Step(t, false, 0.7f, 0f, true, false);
        check("braking: held at the line 2 s after the way looks clear", b.Active && r != null);
        for (; t < 7; t += 0.2) r = b.Step(t, false, 0.7f, 0f, true, false);
        check("braking: lets go after 2.5 s clear", !b.Active);
    }
}
