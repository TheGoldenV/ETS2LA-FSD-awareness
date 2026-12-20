using System.Numerics;
using CrossTraffic;

static class RecoveryTests
{
    public static void Run(Action<string, bool> check)
    {
        Stuck S(double t, float speed = 0, int gear = 1, bool hit = false, bool contact = true, bool push = false, float turned = 0,
                float behind = 30, bool approaching = false, float z = 0, bool allowed = true, bool kick = false, bool straight = true)
            => new(t, allowed, speed, gear, kick, new Vector3(0, 0, z), hit, contact, push, turned, straight, behind, approaching);

        // Nosed into a stopped car: stop, reverse in, back off, drive again.
        var r = new Recovery();
        check("rec: idle without trouble", r.Step(S(0, contact: false)) == default);
        check("rec: hit with contact: stops", r.Step(S(1, speed: 2, hit: true)) is { Brake: > 0.3f, Owns: false });
        r.Step(S(1.5));
        var shift = r.Step(S(2.6));
        check("rec: still and clear behind: presses reverse, no throttle", shift is { Reverse: true, Throttle: 0, Owns: true });
        check("rec: no throttle until the game says reverse", r.Step(S(2.8)).Throttle == 0);
        var back = r.Step(S(3.0, gear: -1));
        check("rec: reverse in: owns the pedals", back.Owns && r.Now == Recovery.Phase.Backing);
        check("rec: backing: throttle", r.Step(S(3.1, gear: -1)).Throttle > 0);
        check("rec: backing at the speed cap: no more throttle", r.Step(S(3.2, speed: -1.2f, gear: -1, z: 1)).Throttle == 0);
        var done = r.Step(S(5, speed: -1, gear: -1, z: 3.6f));
        check("rec: 3.5 m back: presses drive", done is { Drive: true, Throttle: 0 } && r.Now == Recovery.Phase.ToDrive);
        check("rec: drive in: hands back", r.Step(S(5.5, gear: 1)) is { Owns: false } && r.Now == Recovery.Phase.Idle);
        r.Step(S(6, contact: true, hit: true));
        check("rec: only one try per crash", r.Now == Recovery.Phase.Idle);

        // Reverse never comes in: hold and call you.
        var n = new Recovery();
        n.Step(S(0, hit: true)); n.Step(S(1.1)); n.Step(S(1.2));
        check("rec: reverse not engaging: holds", n.Step(S(4.5)) is { Brake: > 0, Throttle: 0, Owns: false } && n.Now == Recovery.Phase.Held);
        check("rec: held until you take over", n.Step(S(30)).Panel!.StartsWith("STOPPED"));
        check("rec: assists off lets go", n.Step(S(31, allowed: false)) == default || n.Now == Recovery.Phase.Idle);

        // In reverse but not moving back (pedals swapped, say).
        var m = new Recovery();
        m.Step(S(0, hit: true)); m.Step(S(1.1)); m.Step(S(1.2)); m.Step(S(1.4, gear: -1));
        check("rec: not moving back: back to drive", m.Step(S(4.5, gear: -1)) is { Drive: true, Throttle: 0 });

        // Someone comes up behind mid-reverse.
        var b = new Recovery();
        b.Step(S(0, hit: true)); b.Step(S(1.1)); b.Step(S(1.2)); b.Step(S(1.4, gear: -1));
        check("rec: car closes in behind: stops backing", b.Step(S(1.6, speed: -0.8f, gear: -1, behind: 2)) is { Drive: true, Throttle: 0 });
        check("rec: out of reverse on its own: no throttle", new Recovery().Step(S(0, gear: 1)).Throttle == 0);

        // Not enough room, traffic coming, trailer bent: no reverse at all.
        foreach (var (name, st) in new[] { ("little room behind", S(1.2, behind: 4)), ("traffic coming from behind", S(1.2, approaching: true)),
                                           ("trailer not straight", S(1.2, straight: false)) })
        {
            var q = new Recovery();
            q.Step(S(0, hit: true)); q.Step(S(0.1));
            check($"rec: {name}: holds, no reverse", q.Step(st) is { Reverse: false, Throttle: 0 } && q.Now == Recovery.Phase.Held);
        }

        // Pushing against a car without new damage, for 2 s.
        var p = new Recovery();
        p.Step(S(0, push: true));
        check("rec: pushing a moment: nothing yet", p.Step(S(1, push: true)) == default);
        check("rec: pushing 2 s: stops", p.Step(S(2.1, push: true)).Brake > 0);
        // Queue: close but not touching, no damage.
        var qq = new Recovery();
        check("rec: queue 3 m back: nothing", qq.Step(S(0, contact: false, push: true)) == default && qq.Step(S(5, contact: false, push: true)) == default);

        // Spun round facing the traffic: hold, never reverse.
        var sp = new Recovery();
        var spun = sp.Step(S(0, speed: 3, contact: false, turned: 155));
        check("rec: spun round: holds and calls", spun is { Brake: > 0.4f, Reverse: false } && spun.Panel!.StartsWith("SPUN") && spun.Note != null);
        check("rec: spun: keeps holding", sp.Step(S(60, contact: false, turned: 155)) is { Brake: > 0.4f, Throttle: 0 });
        check("rec: spun: kickdown lets go", sp.Step(S(61, kick: true)) is { Brake: 0 } && sp.Now == Recovery.Phase.Idle);
        check("rec: assists off: nothing", new Recovery().Step(S(0, hit: true, allowed: false)) == default);
    }
}
