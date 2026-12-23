using System.Numerics;
using CrossTraffic;

// 23 Dec 07:21:00: a plan that nobody followed, 3.6 s straight ahead at 121 km/h, 5 m beside the lane, into a barrier.
public static class AloneTests
{
    public static void Run(Action<string, bool> check)
    {
        Alone.View V(double t, float? ask, float blue = 3f, float speed = 33f, bool you = false, bool on = true, bool kept = false, bool other = false) => new(t, on, speed, ask, kept, you, other, blue, 0.04f);
        Alone After(params Alone.View[] views) { var a = new Alone(); foreach (var v in views) a.Step(v); return a; }

        check("lane assist steering: not alone", !After(V(1, 0.02f), V(1.1, 0.02f), V(5, -0.01f)).Now);
        check("lane assist silent for 0.3 s with a plan there: alone", After(V(1, 0.02f), V(1.4, null)).Now);
        check("one reading of exactly 0 is not yet silence", !After(V(1, 0.02f), V(1.1, 0f)).Now);
        check("0.3 s of exactly 0 is", After(V(1, 0.02f), V(1.1, 0f), V(1.4, 0f)).Now);
        check("our own tick stalled past its last word: still noticed", After(V(1, null) with { LastAsk = 0.6 }).Now);
        check("lane assist never steered: that is you driving with cruise control", !After(V(1, null), V(30, null)).Now);
        check("nor 20 s after it last did", !After(V(1, 0.02f), V(1.2, null, on: false), V(30, null)).Now);
        check("at town speed stopping is the better answer", !After(V(1, 0.02f, speed: 7f), V(1.4, null, speed: 7f)).Now);
        check("you steer: yours", !After(V(1, 0.02f), V(1.3, null, you: true), V(1.6, null)).Now);
        check("you take the wheel later: over at once", !After(V(1, 0.02f), V(1.4, null), V(1.5, null, you: true)).Now);
        check("the assists go off: over", !After(V(1, 0.02f), V(1.4, null), V(1.5, null, on: false)).Now);
        check("another part of ours steers: its business", !After(V(1, 0.02f), V(1.4, null, other: true)).Now && !After(V(1, 0.02f), V(1.4, null), V(1.5, null, other: true)).Now);
        check("lane keep on its own account: not alone, and alone once that gives up", !After(V(1, null, kept: true), V(9, null, kept: true)).Now && After(V(1, null, kept: true), V(1.1, null)).Now);

        var back = After(V(1, 0.02f), V(1.4, null));
        back.Step(V(2.0, -0.96f, blue: 0.3f)); back.Step(V(2.5, -0.96f, blue: 0.3f));
        check("ETS2LA comes back with full lock: it does not get the wheel", back.Now);
        back.Step(V(3.0, 0.02f, blue: 2f)); back.Step(V(3.6, 0.02f, blue: 2f));
        check("nor with its line 2 m away", back.Now);
        back.Step(V(4.0, 0.02f, blue: 0.4f)); back.Step(V(4.2, 0.02f, blue: 0.4f));
        check("nor after 0.2 s of good sense", back.Now);
        string? said = back.Step(V(4.5, 0.02f, blue: 0.4f));
        check("after 0.4 s of it, it does, and the diary says so", !back.Now && said!.Contains("ETS2LA steers again after 3.1 s"));

        var slow = After(V(1, 0.02f), V(1.4, null)); slow.Step(V(9, null, speed: 0f));
        check("standing with no word from ETS2LA: still alone, so the brake stays on", slow.Now);
        slow.Step(V(9.1, 0.3f, speed: 0f));
        check("standing and ETS2LA steers: its business again", !slow.Now);

        // Three lanes east, 4.5 m apart, and one coming back beyond them. The truck is 5 m right of the outer one.
        Vector3[] Lane(float z, bool back = false) { var l = Enumerable.Range(0, 60).Select(i => new Vector3(i * 10f, 0, z)).ToArray(); return back ? l.Reverse().ToArray() : l; }
        Vector3[] outer = Lane(0), middle = Lane(-4.5f), inner = Lane(-9), coming = Lane(9);
        var lanes = new List<Vector3[]> { inner, middle, outer };
        Vector3 east = Vector3.UnitX;
        var way = (Vector3[] l) => ReferenceEquals(l, coming) ? -1 : 1;
        check("5 m beside the road, no lane under it", LanePath.Follow(lanes, new(100, 0, 5), east, 200f, way: way) == null);
        var home = LanePath.Nearest(lanes, new(100, 0, 5), east, 200f, 6.5f, null, way);
        check("the nearest lane is the outer one, and it leads on", home != null && MathF.Abs(home.Points[0].Z) < 0.1f && home.Points[^1].X > 290f);
        var off = LanePath.Nearest(lanes, new(100, 0, 5), Vector3.Normalize(new Vector3(1, 0, 0.5f)), 200f, 6.5f, null, way);
        check("also when pointing 27 degrees away from it", off != null && MathF.Abs(off.Points[0].Z) < 0.1f);
        check("8 m away is too far", LanePath.Nearest(lanes, new(100, 0, 8), east, 200f, 6.5f, null, way) == null);
        check("a lane coming the other way is none, however near", LanePath.Nearest(new List<Vector3[]> { outer, coming }, new(100, 0, 6), east, 200f, 6.5f, null, way) is { } p && MathF.Abs(p.Points[0].Z) < 0.1f);
        check("nor one behind a rail: then the next", LanePath.Nearest(lanes, new(100, 0, -2), east, 200f, 6.5f, null, way, at => at.Z < -2f) is { } q && MathF.Abs(q.Points[0].Z + 4.5f) < 0.1f);

        // Lane keep, alone: starts 5 m off, does not give up, and brings the truck back without throwing it about.
        double psi = 0.02, z = 5, k = 0; float wheel = 0, most = 0, hardest = 0, past = 0; var keep = new LaneKeep(); int silent = 0; double x = 0;
        for (int i = 0; i < 160; i++)
        {
            var o = keep.Step(new KeepView(1 + i * 0.05, true, true, false, 0.5, 33.6f, (float)z, (float)-psi, 0f, 300f, (float)k, -0.155f, wheel, Alone: true));
            if (o.Steer is not float s) { silent++; continue; }
            wheel += (s - wheel) * 0.2f;
            k = Math.Clamp(wheel * -0.155, -6.5 / (33.6 * 33.6), 6.5 / (33.6 * 33.6));
            psi += k * 33.6 * 0.05; x += 33.6 * 0.05; z += Math.Sin(psi) * 33.6 * 0.05;
            most = MathF.Max(most, (float)z); past = MathF.Min(past, (float)z); hardest = MathF.Max(hardest, MathF.Abs((float)k) * 33.6f * 33.6f);
        }
        check($"lane keep alone, 5 m off at 121 km/h: back within 1 m after 8 s ({z:F2} m), not past the middle ({past:F1} m), never more than {most:F1} m off, {hardest:F1} m/s2 sideways", silent == 0 && Math.Abs(z) < 1 && past > -0.4f && most < 6f && hardest <= 5.1f);
        check("without that flag it stays out of it 5 m off, as before", new LaneKeep().Step(new KeepView(1, true, true, false, 1, 33f, 5f, 0, 0f, 300f, 0, -0.155f)).Steer == null);

        // No lane at all: the limiter holds the wheel, slows down to a stop and stays there.
        var guard = new SteerGuard(); float v = 33.6f; bool held = true, straight = true; double t = 1;
        for (; t < 25; t += 0.1)
        {
            var o = guard.Step(new GuardView(t, true, true, false, false, v, 0.02f, -0.155f, 99f, 1f, 0f, null, true));
            held &= o.Owns && o.Pedal > 0f; straight &= o.Steer is float s && MathF.Abs(s) <= 0.021f;
            v = MathF.Max(0f, v - o.Pedal * 28f * 0.1f);
        }
        check("no lane anywhere: wheel held as it was, slowed to a stop, brake on", held && straight && v == 0f);
        var free = guard.Step(new GuardView(t, true, true, false, false, 0f, 0f, -0.155f, 99f, 1f, 0f, 0.1f, false));
        check("ETS2LA steers again: let go", guard.Now == SteerGuard.State.Idle && !free.Owns);
    }
}
