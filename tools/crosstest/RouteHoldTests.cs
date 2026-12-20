using System.Text.Json;
using CrossTraffic;

static class RouteHoldTests
{
    // One tick of the hold: route, speed (km/h) and what steers.
    static HoldOut Tick(RouteHold h, double t, bool route, float kmh, bool laneKeep = false, bool toll = false,
                        bool you = false, bool kickdown = false, bool allowed = true, bool ever = true)
        => h.Step(new HoldView(t, allowed, route, ever, kmh / 3.6f, laneKeep, toll, you, kickdown));

    public static void Run(Action<string, bool> check)
    {
        // The 23:04 case: standing in a junction, route goes, nobody steers.
        var h = new RouteHold();
        Tick(h, 0, true, 0);
        var a = Tick(h, 0.1, false, 0);
        var b = Tick(h, 0.7, false, 2);
        check("route hold: not in the first half second (a re-plan)", a.Brake == 0f);
        check("route hold: route gone at 0 km/h, nobody steering: holds", b.Brake > 0f && h.Holding && b.Note != null);
        var c = Tick(h, 5, false, 0);
        check("route hold: still holding later, one diary line only", c.Brake > 0f && c.Note == null && c.Panel != null);
        var d = Tick(h, 60, false, 0);
        check("route hold: no time limit (in a junction the route only comes back once out)", d.Brake > 0f);
        var e = Tick(h, 61, true, 0);
        check("route hold: route back: released", e.Brake == 0f && !h.Holding && e.Note != null);

        // Motorway: going straight at 90, route drops: nothing, as before.
        h = new RouteHold();
        Tick(h, 0, true, 90);
        bool any = false;
        for (double t = 0.1; t < 20; t += 0.1) any |= Tick(h, t, false, 90).Brake > 0f;
        check("route hold: dropout at 90 km/h: never brakes", !any);

        // You steering: never held.
        h = new RouteHold();
        Tick(h, 0, true, 15);
        any = false;
        for (double t = 0.1; t < 10; t += 0.1) any |= Tick(h, t, false, 15, you: t % 1.5 < 0.15).Brake > 0f;
        check("route hold: you steering in taps: never brakes", !any);

        // You steered a moment before the route went: yours.
        h = new RouteHold();
        Tick(h, 0, true, 15, you: true);
        any = false;
        for (double t = 0.1; t < 10; t += 0.1) any |= Tick(h, t, false, 15).Brake > 0f;
        check("route hold: steered just before the route went: never brakes", !any);

        // Holding, then you steer: released, and stays released though you let go.
        h = new RouteHold();
        Tick(h, 0, true, 5);
        Tick(h, 0.1, false, 5);
        Tick(h, 1, false, 3);
        var f = Tick(h, 2, false, 0, you: true);
        var g = Tick(h, 6, false, 0);
        check("route hold: you steer: released, and not again until the route is back", f.Brake == 0f && f.Note != null && g.Brake == 0f);
        Tick(h, 7, true, 10);
        Tick(h, 8, false, 10);
        check("route hold: after the route came back, a new loss holds again", Tick(h, 9, false, 10).Brake > 0f);

        // Kickdown releases, once held for a moment.
        h = new RouteHold();
        Tick(h, 0, true, 5); Tick(h, 0.1, false, 5); Tick(h, 1, false, 3);
        var blip = Tick(h, 2, false, 0, kickdown: true);
        Tick(h, 2.1, false, 0);
        check("route hold: a one-tick full-throttle blip does not release", blip.Brake > 0f && Tick(h, 2.2, false, 0).Brake > 0f);
        Tick(h, 3, false, 0, kickdown: true); Tick(h, 3.1, false, 0, kickdown: true); Tick(h, 3.2, false, 0, kickdown: true);
        var k = Tick(h, 3.3, false, 0, kickdown: true);
        check("route hold: full throttle held 0.3 s releases", k.Brake == 0f && !h.Holding && Tick(h, 4, false, 0).Brake == 0f);

        // A blip as the route goes (cruise control's throttle stepping up) does not cancel the hold.
        h = new RouteHold();
        Tick(h, 0, true, 0);
        Tick(h, 0.1, false, 0, kickdown: true);
        Tick(h, 0.2, false, 0);
        check("route hold: blip in the first half second: still holds", Tick(h, 0.7, false, 3).Brake > 0f);

        // Lane keep steering: no hold; when it gives up, hold (the 23:04 truck went to 47 km/h after that).
        h = new RouteHold();
        Tick(h, 0, true, 15);
        var lk = Tick(h, 1, false, 15, laneKeep: true);
        Tick(h, 2, false, 20, laneKeep: true);
        var gaveUp = Tick(h, 3, false, 30);
        check("route hold: lane keep steering: no hold", lk.Brake == 0f);
        check("route hold: lane keep gave up: holds, even though cruise control has sped up", gaveUp.Brake > 0f);
        var again = Tick(h, 4, false, 10, laneKeep: true);
        check("route hold: lane keep steering again: released", again.Brake == 0f && !h.Holding);

        // Lane keep carried it up to road speed, then gave up: no hold (the motorway rule).
        h = new RouteHold();
        Tick(h, 0, true, 20);
        for (double t = 0.1; t < 15; t += 0.1) Tick(h, t, false, 20 + (float)t * 4, laneKeep: true);
        any = false;
        for (double t = 15; t < 25; t += 0.1) any |= Tick(h, t, false, 80).Brake > 0f;
        check("route hold: never starts above 50 km/h", !any);

        // Toll guide steering counts as steering.
        h = new RouteHold();
        Tick(h, 0, true, 10);
        check("route hold: toll guide steering: no hold", Tick(h, 1, false, 10, toll: true).Brake == 0f);

        // Assists off: never; turned back on, starts afresh.
        h = new RouteHold();
        Tick(h, 0, true, 5); Tick(h, 0.1, false, 5); Tick(h, 1, false, 3);
        var off = Tick(h, 2, false, 3, allowed: false);
        check("route hold: assists off: released", off.Brake == 0f && !h.Holding);
        check("route hold: assists off: stays off", Tick(h, 5, false, 3, allowed: false).Brake == 0f);
        Tick(h, 6, false, 40);
        check("route hold: assists on again at 40 km/h with no route: no hold (judged from then)", Tick(h, 8, false, 40).Brake == 0f);

        // Never had a route: nothing.
        h = new RouteHold();
        bool never = false;
        for (double t = 0; t < 5; t += 0.1) never |= Tick(h, t, false, 5, ever: false).Brake > 0f;
        check("route hold: no route since ETS2LA started: nothing", !never);

        Replay(check);
    }

    // Every recording on this PC through the hold: when it would have held, and that it never holds
    // against your steering or at motorway speed.
    static void Replay(Action<string, bool> check)
    {
        string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "CrossTrafficEvents");
        if (!Directory.Exists(dir)) { Console.WriteLine("info route hold: no recordings on this PC"); return; }
        int files = 0, holds = 0, againstYou = 0, fast = 0;
        double at2304 = -1;
        foreach (var file in Directory.GetFiles(dir, "*.json").OrderBy(f => f))
        {
            JsonElement frames;
            try
            {
                using var doc = JsonDocument.Parse(File.ReadAllText(file));
                frames = doc.RootElement.GetProperty("frames").Clone();
            }
            catch { continue; }
            files++;
            var h = new RouteHold();
            bool was = false;
            foreach (var f in frames.EnumerateArray())
            {
                if (!f.TryGetProperty("t", out var tt) || !f.TryGetProperty("me", out var me)) continue;
                double t = tt.GetDouble();
                bool route = f.TryGetProperty("plan", out var plan) && plan.ValueKind == JsonValueKind.Array && plan.GetArrayLength() > 0;
                bool allowed = (!f.TryGetProperty("assists", out var asg) || asg.ValueKind != JsonValueKind.False)
                               && !(f.TryGetProperty("mode", out var md) && md.GetString() == "AdaptiveCruiseControlOnly");
                float speed = me.GetProperty("speed").GetSingle();
                string panel = f.TryGetProperty("panel", out var p) && p.ValueKind == JsonValueKind.Array
                    ? string.Join(" | ", p.EnumerateArray().Select(x => x.GetString())) : "";
                float steer = 0f, yours = 0f;
                if (f.TryGetProperty("you", out var you) && you.ValueKind == JsonValueKind.Object)
                {
                    if (you.TryGetProperty("steer", out var s)) steer = s.GetSingle();
                    if (you.TryGetProperty("yours", out var y)) yours = y.GetSingle();
                }
                var o = h.Step(new HoldView(t, allowed, route, true, speed,
                    panel.Contains("LANE KEEP: following"), panel.Contains("TOLL GUIDE") || panel.Contains("STEER YOURSELF:"),
                    MathF.Abs(steer) > 0.15f, yours > 0.9f));
                bool now = o.Brake > 0f;
                string clock = f.TryGetProperty("clock", out var cl) ? cl.GetString() ?? "" : "";
                if (now && !was)
                {
                    holds++;
                    if (speed > 60f / 3.6f) fast++;
                    Console.WriteLine($"      hold: {Path.GetFileName(file)[..15]} {clock} at {speed * 3.6f:F0} km/h");
                    if (clock.StartsWith("23:04:3") && Path.GetFileName(file).StartsWith("20261210-2304") && at2304 < 0)
                        at2304 = TimeSpan.Parse(clock).TotalSeconds;
                }
                if (now && MathF.Abs(steer) > 0.15f) againstYou++;
                was = now;
            }
        }
        Console.WriteLine($"      route hold over {files} recordings: {holds} holds");
        if (files == 0) return;
        check("route hold replay: never brakes while you steer", againstYou == 0);
        check("route hold replay: never starts at motorway speed (over 60 km/h)", fast == 0);
        bool have2304 = File.Exists(Path.Combine(dir, "20261210-230446-crash.json"));
        if (have2304)
            check($"route hold replay: the 23:04 junction holds by 23:04:33.5 ({(at2304 < 0 ? "none" : TimeSpan.FromSeconds(at2304).ToString(@"hh\:mm\:ss\.f"))})",
                  at2304 > 0 && at2304 <= new TimeSpan(23, 4, 33).TotalSeconds + 0.5);
    }
}
