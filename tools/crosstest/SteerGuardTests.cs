using CrossTraffic;

static class SteerGuardTests
{
    const float G = -0.124f;   // the gain the log learned at 101 km/h
    static GuardView V(double t, float speed, float steer, bool on = true, bool allowed = true, bool busy = false, bool you = false,
                       float offset = 99f, float heading = 0f) =>
        new(t, on, allowed, busy, you, speed, steer, G, offset, heading, 0f);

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
        check("steer guard: it brakes", o.Pedal >= 0.4f);
        check("steer guard: steering limited to about 5 m/s² (cap ~0.05)", MathF.Abs(o.Steer!.Value) <= cap + 1e-4f && cap < 0.06f);
        check("steer guard: the diary says what it saw", o.Note != null && o.Note.Contains("steered -0.48") && o.Note.Contains("101 km/h"));

        // Keep demanding full lock while braking at 0.5 (about 4 m/s²): it must hold the cap the whole way down, then let go.
        float v = 28f; double now = 1.0; bool within = true; bool released = false; double releasedAt = 0;
        for (int i = 0; i < 200 && !released; i++)
        {
            now += 0.1;
            var r = g.Step(V(now, v, -0.9f));      // what the game shows is not used while holding
            if (r.Steer is float s)
            {
                float lateral = MathF.Abs(s) * MathF.Abs(G) * v * v;
                within &= lateral <= SteerGuard.HoldLateral + 0.1f;
                v = MathF.Max(0f, v - 4f * 0.1f);
            }
            else if (g.Now == SteerGuard.State.Idle) { released = true; releasedAt = now; }
        }
        check("steer guard: the wheel never asks over 5 m/s² sideways while holding", within);
        check("steer guard: lets go once slow (under 30 km/h), within the 10 s", released && v < SteerGuard.ReleaseSpeed + 0.5f && releasedAt - 1.0 < 10.1);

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

        // Held more than 10 s at speed (brake not working): hands back, then does not re-trip for 3 s.
        g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        for (double t = 0.2; t < 10.0; t += 0.1) g.Step(V(t, 28f, -0.5f));
        check("steer guard: still holding at 9.9 s", g.Now == SteerGuard.State.Holding);
        g.Step(V(10.5, 28f, -0.5f));
        check("steer guard: 10 s up, hands the steering back", g.Now == SteerGuard.State.Idle);

        check("steer guard: status line says what it does", new SteerGuard().Status == "" && StatusAfter(true).Contains("holding"));
    }

    static string StatusAfter(bool trip)
    {
        var g = new SteerGuard();
        g.Step(V(0, 28f, 0f)); g.Step(V(0.1, 28f, -0.5f));
        return g.Status;
    }
}
