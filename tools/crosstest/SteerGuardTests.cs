using CrossTraffic;

static class SteerGuardTests
{
    const float G = -0.124f;   // the gain the log learned at 101 km/h
    static GuardView V(double t, float speed, float steer, bool on = true, bool allowed = true, bool busy = false, bool you = false,
                       float offset = 99f, float heading = 0f, float? ask = -0.9f, float g = G) =>
        new(t, on, allowed, busy, you, speed, steer, g, offset, heading, 0f, ask);

    public static void Run(Action<string, bool> check)
    {
        // A calm road: nothing happens, also through a real bend.
        var g = new SteerGuard();
        bool quiet = true;
        for (double t = 0; t < 3; t += 0.1) quiet &= g.Step(V(t, 28f, 0.02f)).Owns == false;
        for (double t = 3; t < 6; t += 0.1) quiet &= g.Step(V(t, 28f, 0.07f)).Owns == false;   // about 7 m/s² sideways
        check("steer guard: calm road and a firm bend leave it alone", quiet && g.Now == SteerGuard.State.Idle);

        // 13 Dec 12:21: -0.01, then -0.48 at 101 km/h.
        g = new SteerGuard();
        for (double t = 0; t < 1; t += 0.1) g.Step(V(t, 28f, -0.01f));
        var o = g.Step(V(1.0, 28f, -0.48f));
        float cap = SteerGuard.Cap(28f, G, SteerGuard.HoldLateral);
        check("steer guard: full-lock jump at 101 km/h takes the wheel on the spot", o.Owns && o.Steer is float && g.Now == SteerGuard.State.Holding);
        check("steer guard: does not brake at once", o.Pedal == 0f);
        check("steer guard: steering limited to about 5 m/s² (cap ~0.05)", MathF.Abs(o.Steer!.Value) <= cap + 1e-4f && cap < 0.06f);
        check("steer guard: the diary says what it saw", o.Note != null && o.Note.Contains("steered -0.48") && o.Note.Contains("101 km/h"));

        // Keep demanding full lock while it slows down gently (0.12, about 3.5 m/s²): it must hold the cap the whole way down, then let go.
        float v = 28f; double now = 1.0; bool within = true; float hardest = 0f; bool released = false; double releasedAt = 0;
        for (int i = 0; i < 200 && !released; i++)
        {
            now += 0.1;
            var r = g.Step(V(now, v, -0.9f));      // what the game shows is not used while holding
            if (r.Steer is float s)
            {
                float lateral = MathF.Abs(s) * MathF.Abs(G) * v * v;
                within &= lateral <= SteerGuard.HoldLateral + 0.1f;
                hardest = MathF.Max(hardest, r.Pedal);
                if (r.Pedal > 0f) v = MathF.Max(0f, v - 3.5f * 0.1f);
            }
            else if (g.Now == SteerGuard.State.Idle) { released = true; releasedAt = now; }
        }
        check("steer guard: the wheel never asks over 5 m/s² sideways while holding", within);
        check("steer guard: lets go once slow (under 30 km/h), within 10 s", released && v < SteerGuard.ReleaseSpeed + 0.5f && releasedAt - 1.0 < 10.1);

        check("steer guard: the demand lasts: brakes, but never harder than 0.15", hardest is > 0.05f and <= 0.15f);

        // 20 Dec 14:24:47.9: 0.2 s of -0.38 at 168 km/h as the route came back. Then ETS2LA is calm again.
        g = new SteerGuard();
        for (double t = 0; t < 1; t += 0.05) g.Step(V(t, 46.6f, 0.00f, ask: 0f, g: -0.075f));
        float worst = 0f, pedal = 0f; double back = 0; string said = "";
        for (double t = 1; t < 3 && back == 0; t += 0.05)
        {
            float asks = t < 1.2 ? -0.38f : 0.01f;
            var r = g.Step(V(t, 46.6f, t < 1.05 ? asks : 0f, ask: asks, g: -0.075f));
            worst = MathF.Max(worst, MathF.Abs(r.Steer ?? 0f) * 0.075f * 46.6f * 46.6f);
            pedal = MathF.Max(pedal, r.Pedal);
            if (!r.Owns) { back = t; said = r.Note ?? ""; }
        }
        check($"steer guard: a 0.2 s jerk at 168 km/h: no braking, wheel back in {back - 1:F2} s", pedal == 0f && back is > 1.4 and < 1.7 && worst < 5.1f);
        check("steer guard: and the diary says it did not brake", said.Contains("calm again") && said.Contains("did not brake"));

        // The demand calms down while it is slowing: hands back then, not at 30 km/h.
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f, ask: 0f));
        for (double t = 0.1; t < 1.5; t += 0.1) g.Step(V(t, 28f - (float)t, -0.5f));
        bool slowing = g.Status.Contains("slowing");
        for (double t = 1.5; t < 2.0; t += 0.1) g.Step(V(t, 26f, 0f, ask: 0.02f));
        check("steer guard: slowing, then ETS2LA is calm: hands back at once", slowing && g.Now == SteerGuard.State.Idle);

        // 20 Dec 14:27:41.8: the route went while it held, lane keep started, and both sent steering.
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        var other = g.Step(V(0.2, 28f, -0.5f, busy: true));
        check("steer guard: lane keep takes over: lets go, never both", g.Now == SteerGuard.State.Idle && other.Steer == null);

        // Above 50 km/h only.
        g = new SteerGuard();
        for (double t = 0; t < 1; t += 0.1) g.Step(V(t, 10f, 0.0f));
        check("steer guard: junction speed, full lock is fine (not its business)", !g.Step(V(1, 10f, -0.9f)).Owns);

        // Not while you steer, not off, not with the assists off, not with another helper steering.
        foreach (var (name, view) in new (string, GuardView)[]
        {
            ("you steer", V(1, 28f, -0.5f, you: true)),
            ("switched off", V(1, 28f, -0.5f, on: false)),
            ("assists off", V(1, 28f, -0.5f, allowed: false)),
            ("lane keep or toll guide on", V(1, 28f, -0.5f, busy: true)),
            ("reversing", V(1, -20f, -0.5f)),
        })
        {
            g = new SteerGuard();
            g.Step(V(0.9, 28f, 0f));
            check($"steer guard: leaves it alone when {name}", !g.Step(view).Owns);
        }

        // You take over while it holds.
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        check("steer guard: holding", g.Now == SteerGuard.State.Holding);
        var take = g.Step(V(0.3, 28f, -0.5f, you: true));
        check("steer guard: you steer, it lets go at once and sends nothing", g.Now == SteerGuard.State.Idle && take.Steer == null && !take.Owns);
        check("steer guard: and does not grab it back for 3 s", !g.Step(V(1.0, 28f, -0.5f)).Owns && g.Step(V(3.6, 28f, -0.5f)).Owns);

        // The map lane under it steers it back towards the lane's middle (right of it: steer left, positive with this gain).
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f));
        float last = 0f;
        for (int i = 1; i <= 15; i++) last = g.Step(V(i * 0.1, 28f, -0.5f, offset: 1.2f)).Steer ?? 0f;
        check("steer guard: holding on a lane 1.2 m off steers back towards it", last > 0.001f && last <= cap + 1e-4f);

        // Held more than 15 s at speed (brake not working): hands back, then does not re-trip for 3 s.
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        for (double t = 0.2; t < 15.0; t += 0.1) g.Step(V(t, 28f, -0.5f));
        check("steer guard: still holding at 14.9 s", g.Now == SteerGuard.State.Holding);
        g.Step(V(15.5, 28f, -0.5f));
        check("steer guard: 15 s up, hands the steering back", g.Now == SteerGuard.State.Idle);

        check("steer guard: status line says what it does", new SteerGuard().Status == "" && StatusAfter(true).Contains("holding"));
    }

    static string StatusAfter(bool trip)
    {
        var g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        return g.Status;
    }
}
