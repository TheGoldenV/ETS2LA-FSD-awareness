using System.Numerics;
using BlindSpotBeeper;

/// <summary>Exit coach and plan repair: which lane the route needs, how it asks for it, and which way through a junction to take instead.</summary>
static class RouteTests
{
    public static void Run(Action<string, bool> check)
    {
        Lanes(check);
        Asking(check);
        Remembers(check);
        Seams(check);
    }

    private static Leg L(float length, int lanes, ulong junction, params (int, int)[] through) => new(length, lanes, junction, through);

    private static void Lanes(Action<string, bool> check)
    {
        const float fast = 25f; // 90 km/h
        // Three lanes, the exit leaves from the rightmost.
        var exit = new[] { L(900, 3, 1, (0, 0)), L(300, 1, 2) };
        check("exit coach: already in the exit lane, nothing to do", ExitMath.Next(exit, 0, fast) == null);
        check("exit coach: third lane, exit from the first: two to the right", ExitMath.Next(exit, 2, fast) is { Side: 1, Lanes: 2, Total: 2, Junction: 1 });
        check("exit coach: the metres left are those of the road", ExitMath.Next(exit, 2, fast)?.Room == 900f);

        // Straight on where the right lane is the one that leaves.
        var on = new[] { L(600, 3, 1, (1, 0), (2, 1)), L(800, 2, 2) };
        check("exit coach: right lane leaves, the route goes on: one to the left", ExitMath.Next(on, 0, fast) is { Side: -1, Lanes: 1 });
        check("exit coach: either of the lanes that go on will do", ExitMath.Next(on, 1, fast) == null && ExitMath.Next(on, 2, fast) == null);

        check("exit coach: says nothing where the way on is not known", ExitMath.Next(new[] { L(400, 3, 1) }, 2, fast) == null);
        check("exit coach: says nothing when no lane goes there", ExitMath.Next(new[] { L(400, 3, 1, (0, 0)), L(200, 1, 2, (5, 0)) }, 0, fast) == null);
        check("exit coach: a lane that is not on the road is no lane", ExitMath.Next(exit, 3, fast) == null && ExitMath.Next(exit, -1, fast) == null);

        // 22 Dec 00:21:45 to 00:21:57, as the map has it: the change was only planned on the last 15 m between two junctions.
        var dec22 = new[] { L(105, 2, 1, (0, 1), (1, 2)), L(75, 3, 2, (1, 0), (2, 1)), L(15, 2, 3, (1, 0)), L(237, 1, 4) };
        check("exit coach: 22 Dec 00:21:45, one lane left asked for two junctions early", ExitMath.Next(dec22, 0, 24f) is { Side: -1, Lanes: 1, Total: 1, Room: >= 105f and < 181f, Junction: 3 });
        check("exit coach: 22 Dec 00:21:52, the 15 m behind the next junction do not count as road to do it on", ExitMath.Next(dec22.Skip(1).ToArray(), 1, 24f) is { Side: -1, Room: 75f });
        check("exit coach: 22 Dec, on the 15 m themselves it is still said", ExitMath.Next(dec22.Skip(2).ToArray(), 0, 12f) is { Side: -1, Room: 15f });
        // 22 Dec 07:25:44: moved out to the left at 112 km/h, the route needs the right lane three junctions on.
        var exit22 = new[] { L(390, 2, 1, (0, 1), (1, 2)), L(129, 3, 2, (0, 0), (1, 0), (2, 1)), L(86, 2, 3, (0, 0), (1, 1)), L(121, 2, 4, (0, 1), (0, 0), (1, 2)), L(41, 3, 5, (0, 0)), L(52, 1, 6) };
        check("exit coach: 22 Dec 07:25:44, one lane right known 390 m before the plan ran out of road", ExitMath.Next(exit22, 1, 31f) is { Side: 1, Lanes: 1, Room: >= 390f });
        check("exit coach: 22 Dec 07:25:39, no overtaking there", ExitMath.NoPassing(exit22, 0, 31f));

        // A junction in between with plenty of road behind it.
        var later = new[] { L(100, 2, 1, (0, 0), (1, 1)), L(1500, 2, 2, (0, 0)), L(300, 1, 3) };
        check("exit coach: a long road behind the next junction counts as room", ExitMath.Next(later, 1, fast)?.Room == 1600f);
        Leg[] Two(float between) => new[] { L(700, 3, 1, (0, 0), (1, 1)), L(between, 2, 2, (0, 0)), L(300, 1, 3) };
        check("exit coach: one lane now, the other after the junction if there is road for it", ExitMath.Next(Two(900), 2, fast) is { Side: 1, Lanes: 1, Total: 1 });
        check("exit coach: both now if the road after it is short", ExitMath.Next(Two(75), 2, fast) is { Side: 1, Lanes: 2, Total: 2 });
        check("exit coach: a short road after it that no lane gets past is left out", ExitMath.Next(new[] { L(700, 3, 1, (0, 0), (1, 1)), L(75, 2, 2, (4, 0)), L(300, 1, 3) }, 2, fast) is { Side: 1, Total: 1 });

        check("exit coach: starts further out at speed, and for more lanes", ExitMath.Lead(1, 30f) > ExitMath.Lead(1, 14f) && ExitMath.Lead(2, 30f) > ExitMath.Lead(1, 30f) + 250f);
        check("exit coach: at least 250 m a lane on a motorway", ExitMath.Lead(3, 21f) >= 750f);
        check("exit coach: no change, no distance", ExitMath.Lead(0, 30f) == 0f);

        check("exit coach: no overtaking just before the exit", ExitMath.NoPassing(new[] { L(500, 3, 1, (0, 0)), L(300, 1, 2) }, 0, fast));
        check("exit coach: overtaking is fine with 3 km to go", !ExitMath.NoPassing(new[] { L(3000, 3, 1, (0, 0)), L(300, 1, 2) }, 0, fast));
        check("exit coach: overtaking is fine where the left lane goes on as well", !ExitMath.NoPassing(on, 1, fast));
    }

    /// <summary>
    ///  A road with an exit at its end, and what Pathfinding, Lane Guard and you do on it. Pressing the indicator makes a lane
    ///  change four seconds later, unless the lane is taken (held for 20 s, then given up) or it is ignored.
    /// </summary>
    private sealed class Road(int lanes, int lane, float room, float speed, int exit = 0)
    {
        public readonly ExitAsk Coach = new();
        public readonly List<(double T, int Side)> Presses = new();
        public readonly List<string> Notes = new();
        public int Lane = lane, Late;
        public float Room = room, Speed = speed, MostBrake;
        public double Now, LateAt = -1;
        public bool Taken, Deaf, Busy;
        public float Flow;
        public int YouSteer;
        public string Status = "";
        private int blinker, given;
        private double changeAt = -1, offAt = -1;
        private bool yours;

        /// <summary>You use the stalk yourself.</summary>
        public void You(int side) { yours = blinker != 0; given = blinker == 0 ? side : 0; blinker = blinker == 0 ? side : 0; changeAt = -1; }
        public int Blinker => blinker;
        /// <summary>You steer it out a lane again.</summary>
        public void Drift(int to) { Lane = to; }

        public void Go(double seconds, Func<Road, bool>? until = null)
        {
            for (double end = Now + seconds; Now < end && (until == null || !until(this)) && Room > 0;)
            {
                Now += 0.1;
                Room -= Speed * 0.1f;
                bool holding = blinker != 0 && Taken && given == 0 && !Deaf;
                if (changeAt > 0 && !Taken && Now >= changeAt) { Lane -= blinker; changeAt = -1; offAt = Now + 0.5; }
                if (changeAt > 0 && Taken && Now >= changeAt + 20) { changeAt = -1; offAt = Now; }
                if (offAt > 0 && Now >= offAt) { blinker = 0; offAt = -1; yours = false; }
                var legs = new[] { new Leg(Room, lanes, 7, new[] { (exit, 0) }), new Leg(400, 1, 8, Array.Empty<(int, int)>()) };
                var step = Coach.Step(new CoachView(Now, true, holding || Busy, ExitMath.Next(legs, Lane, Speed), Speed, 0f, blinker, given, yours, YouSteer,
                    changeAt > 0 ? blinker : 0, Taken, Flow, false));
                given = 0;
                Status = step.Status;
                if (step.Note != null) Notes.Add(step.Note);
                if (step.TooLate) { Late++; LateAt = Now; changeAt = -1; offAt = Now + 0.5; }
                MostBrake = MathF.Max(MostBrake, step.Brake);
                Speed = MathF.Max(0f, Speed - step.Brake * 8f * 0.1f);
                if (step.Press == 0) continue;
                Presses.Add((Now, step.Press));
                if (blinker != 0) { blinker = 0; changeAt = -1; continue; }
                (blinker, yours) = (step.Press, false);
                if (!Deaf) changeAt = Now + 4;
            }
        }
    }

    private static void Remembers(Action<string, bool> check)
    {
        // Its own signal stays its own through a junction and into the next stretch.
        CoachView At(double t, Need? need, int blinker, bool allowed = true) => new(t, allowed, false, need, 15f, 0f, blinker, 0, false, 0, 0, false, 0f, false);
        ExitAsk Asked(out double t)
        {
            var a = new ExitAsk();
            for (t = 100; a.Asked == 0 && t < 120; t += 0.05) a.Step(At(t, new Need(Side: 1, Lanes: 1, Total: 1, Room: 130f, Junction: 1UL), 0));
            for (int i = 0; i < 20; i++, t += 0.05) a.Step(At(t, new Need(Side: 1, Lanes: 1, Total: 1, Room: 130f, Junction: 1UL), 1));
            for (int i = 0; i < 40; i++, t += 0.05) a.Step(At(t, null, 1, false));
            return a;
        }
        var same = Asked(out double at);
        check("exit coach: on a junction it does not forget its signal", same.Asked == 1);
        bool again = false;
        for (int i = 0; i < 140; i++, at += 0.05) again |= same.Step(At(at, new Need(Side: 1, Lanes: 1, Total: 1, Room: 130f, Junction: 2UL), 1)).Press == 1;
        check("exit coach: and presses it again when nobody took it up", again);
        var other = Asked(out at);
        int off = 0;
        for (int i = 0; i < 140 && off == 0; i++, at += 0.05) off = other.Step(At(at, new Need(Side: -1, Lanes: 1, Total: 1, Room: 130f, Junction: 2UL), 1)).Press;
        check("exit coach: the next junction wants the other side: its old signal goes off", off == 1);

        // Vehicles: standing only once watched for a while.
        var eyes = new CrossTraffic.Tracker();
        eyes.Update(7, new Vector3(1, 0, 1), 10);
        bool early = eyes.Knows(7, 10.3), later = eyes.Knows(7, 10.8);
        eyes.Update(7, new Vector3(1, 0, 1), 12);
        check("a vehicle just met, or met again, is not a standing one yet", !early && later && !eyes.Knows(7, 12.1));
    }

    private static void Asking(Action<string, bool> check)
    {
        var far = new Road(3, 2, 4000, 25);
        far.Go(60);
        check("exit coach: 4 km out it leaves you alone", far.Presses.Count == 0);
        far.Go(200, r => r.Presses.Count > 0);
        check("exit coach: starts with the road for two lanes at 90 km/h left (over 600 m)", far.Room is > 600f and < 700f && far.Presses[0].Side == 1);
        far.Go(200);
        check("exit coach: third lane to the exit lane, one lane at a time, one press each", far.Lane == 0 && far.Presses.Count == 2 && far.Presses.All(p => p.Side == 1));
        check("exit coach: waits a moment in the middle lane before the next", far.Presses[1].T - far.Presses[0].T > 5.5);
        check("exit coach: in time, so never too late and never on the brake", far.Late == 0 && far.MostBrake == 0f);

        var left = new Road(3, 0, 500, 25, exit: 2);
        left.Go(60);
        check("exit coach: goes left as well", left.Lane == 2 && left.Presses.All(p => p.Side == -1));

        // Pushed out again.
        var back = new Road(3, 1, 420, 20);
        back.Go(20, r => r.Lane == 0);
        back.Go(1);
        back.Drift(1);
        back.Go(12, r => r.Lane == 0);
        check("exit coach: drifting out of the lane again, it asks again", back.Lane == 0 && back.Presses.Count == 2);

        // Given up by Lane Guard because the lane was taken.
        var held = new Road(3, 2, 1200, 22) { Taken = true };
        held.Go(60, r => r.Presses.Count > 1);
        check("exit coach: a change given up after 20 s is asked for again within 5 s", held.Presses.Count == 2 && held.Presses[1].T - held.Presses[0].T < 30);
        held.Taken = false;
        held.Go(20);
        check("exit coach: and made once the lane is free", held.Lane == 0 && held.Late == 0);
        var (free, taken) = (new Road(2, 1, 1200, 22), new Road(2, 1, 1200, 22) { Taken = true });
        free.Go(60, r => r.Presses.Count > 0);
        taken.Go(60, r => r.Presses.Count > 0);
        check("exit coach: starts earlier for a lane with somebody in it", taken.Room > free.Room + 100);

        var deaf = new Road(2, 1, 1200, 14) { Deaf = true };
        deaf.Go(120, r => r.Presses.Count > 1);
        check("exit coach: a signal nobody acted on is switched off, not left blinking", deaf.Presses.Count == 2 && deaf.Blinker == 0);
        deaf.Deaf = false;
        deaf.Go(20);
        check("exit coach: and pressed again", deaf.Lane == 0);

        // Slows down for a gap, gently.
        var slow = new Road(2, 1, 500, 25) { Taken = true, Flow = 25 };
        slow.Go(4);
        check("exit coach: no braking at first", slow.MostBrake == 0f);
        slow.Go(15);
        check("exit coach: later a little slower than the lane beside, never more than 15 km/h", slow.MostBrake is > 0f and <= 0.07f && slow.Speed is < 24.5f and >= 25f - 15f / 3.6f - 0.4f);
        var town = new Road(2, 1, 150, 13) { Taken = true, Flow = 13 };
        town.Go(8);
        check("exit coach: no braking for it at 47 km/h", town.MostBrake == 0f);

        // Too late.
        var late = new Road(2, 1, 400, 25) { Taken = true, Flow = 25 };
        late.Go(60);
        check("exit coach: too late is said once", late.Late == 1 && late.Notes.Count(n => n.StartsWith("too late")) == 1);
        check("exit coach: and then it stays in the lane, no more signals", late.Lane == 1 && late.Status.StartsWith("TOO LATE") && late.Presses.All(p => p.T < late.LateAt) && late.Blinker == 0);
        var never = new Road(3, 2, 40, 25);
        never.Go(3);
        check("exit coach: two lanes in 40 m at 90 km/h are not even tried", never.Presses.Count == 0 && never.Late == 1);

        // You decide.
        var no = new Road(3, 2, 600, 25);
        no.Go(1);
        no.Go(6, r => r.Blinker == 0);
        no.You(-1);
        no.Go(15);
        check("exit coach: you signal the other way, it leaves you alone", no.Coach.Alone && no.Presses.Count == 1 && no.Late == 0);
        var twice = new Road(2, 1, 900, 15);
        twice.Go(60, r => r.Presses.Count == 1);
        twice.Go(1); twice.You(1); twice.Go(8, r => r.Presses.Count == 2);
        check("exit coach: you switch its signal off once, it asks once more", twice.Presses.Count == 2 && !twice.Coach.Alone);
        twice.Go(1); twice.You(1); twice.Go(15);
        check("exit coach: switched off twice, it leaves you alone", twice.Coach.Alone && twice.Presses.Count == 2);
        var steer = new Road(2, 1, 300, 25);
        steer.Go(2);
        steer.YouSteer = -1;
        steer.Go(1);
        check("exit coach: you steer the other way, it leaves you alone", steer.Coach.Alone && steer.Presses.Count == 1);
        var with = new Road(2, 1, 300, 25);
        with.Go(1);
        with.YouSteer = 1;
        with.Go(1);
        check("exit coach: steering the way it wants is no objection", !with.Coach.Alone);
        // "If I manually just go in the third lane": it had not asked for anything yet, so that is not a no.
        var manual = new Road(3, 0, 900, 25);
        manual.Go(2); manual.You(-1); manual.Go(3); manual.Drift(2); manual.Go(0.5); manual.You(-1);
        manual.Go(2);
        check("exit coach: you move out to the third lane yourself, it waits a moment", manual.Presses.Count == 0 && !manual.Coach.Alone);
        manual.Go(35);
        check("exit coach: and then brings you back for the exit", manual.Lane == 0 && manual.Late == 0);

        // 22 Dec 00:21:46: three lanes to the left in all, one of them on the 105 m before the next junction, at 87 km/h.
        var chain = new ExitAsk();
        var one = chain.Step(new CoachView(10, true, false, new Need(-1, 1, 3, 105, 1), 24f, 0f, 0, 0, false, 0, 0, false, 0f, false));
        check("exit coach: more lanes to cross after the next junction do not make the first one too late", one.Press == -1 && !one.TooLate);
        check("exit coach: it says what is needed here and what in all", one.Status.Contains("one lane to the left in 105 m, 3 in all"));
        var three = new ExitAsk().Step(new CoachView(10, true, false, new Need(-1, 3, 3, 105, 1), 24f, 0f, 0, 0, false, 0, 0, false, 0f, false));
        check("exit coach: three lanes on those same 105 m are too late", three.TooLate && three.Press == 0);

        // The plan takes you out of the lane again each time.
        var stay = new ExitAsk();
        int asks = 0;
        for (double t = 0; t < 120; t += 0.1)
        {
            bool outside = t % 10 < 8;     // back out 2 s after each time it got in
            asks += stay.Step(new CoachView(t, true, false, new Need(1, 1, outside ? 2 : 1, 700, 1), 25f, 0f, 0, 0, false, 0, 0, false, 0f, false)).Press != 0 ? 1 : 0;
        }
        check("exit coach: pulled out of the lane again and again, it stops asking", stay.Alone && asks < 15);

        // The next junction is a new one.
        var again = new ExitAsk();
        CoachView V(double t, Need? n, int given = 0) => new(t, true, false, n, 25f, 0f, 0, given, false, 0, 0, false, 0f, false);
        again.Step(V(0, new Need(1, 1, 1, 300, 1)));
        again.Step(V(1, new Need(1, 1, 1, 280, 1), -1));
        check("exit coach: left alone at one junction", again.Alone && again.Step(V(5, new Need(1, 1, 1, 200, 1))).Press == 0);
        check("exit coach: helps again at the next", again.Step(V(9, new Need(1, 1, 1, 300, 2))).Press == 1);

        var busy = new Road(2, 1, 400, 20) { Busy = true };
        busy.Go(5);
        check("exit coach: waits while another feature is moving you", busy.Presses.Count == 0 && busy.Status.Contains("busy"));
        busy.Busy = false;
        busy.Go(1);
        check("exit coach: and goes when that is over", busy.Presses.Count == 1);

        var off = new ExitAsk();
        check("exit coach: nothing at all with the assists off", off.Step(V(1, new Need(1, 1, 1, 100, 1)) with { Allowed = false }) is { Press: 0, Brake: 0f, TooLate: false, Status: "" });
    }

    private static void Seams(Action<string, bool> check)
    {
        static Vector3 P(float x, float z) => new(x, 0, z);
        // Three booths side by side, 4.5 m apart, driving along +z: the first for cars only.
        var booths = new[] { new WayThrough(P(0, 0), P(0, 60), true, 0f), new WayThrough(P(4.5f, 0), P(4.5f, 60), false, 0f), new WayThrough(P(9, 0), P(9, 60), false, 0f) };
        check("plan repair: a booth for cars only is swapped for the one beside it, 200 m out", SeamMath.InsteadOfCars(booths, 0, 200, 20) == 1);
        check("plan repair: not 60 m before it", SeamMath.InsteadOfCars(booths, 0, 60, 20) == -1);
        check("plan repair: at 130 km/h 200 m are too few for a lane", SeamMath.InsteadOfCars(booths, 0, 200, 36) == -1);
        check("plan repair: a booth for trucks stays", SeamMath.InsteadOfCars(booths, 1, 400, 20) == -1);
        check("plan repair: only car booths, then it stays as it is", SeamMath.InsteadOfCars(booths.Select(b => b with { CarsOnly = true }).ToArray(), 0, 400, 20) == -1);
        var split = new[] { new WayThrough(P(0, 0), P(0, 60), true, 0f), new WayThrough(P(0, 0), P(4.5f, 60), false, 0.1f) };
        check("plan repair: from the same lane it can still be swapped just before", SeamMath.InsteadOfCars(split, 0, 20, 20) == 1);

        check("plan repair: takes the way that starts in your lane", SeamMath.Pick(booths, P(9.5f, 0), 2f) == 2);
        check("plan repair: none starts there, none taken", SeamMath.Pick(booths, P(14, 0), 2f) == -1);
        check("plan repair: never the one for cars if another starts there", SeamMath.Pick(split, P(0.3f, 0), 2f) == 1);
        check("plan repair: the one for cars if it is the only one", SeamMath.Pick(booths, P(0.5f, 0), 2f) == 0);
        var fan = new[] { new WayThrough(P(0, 0), P(30, 30), false, 1.4f), new WayThrough(P(0, 0), P(0, 40), false, 0.05f), new WayThrough(P(0, 0), P(-30, 30), false, -1.4f) };
        check("plan repair: the straightest if nothing else speaks for one", SeamMath.Pick(fan, P(0, 0), 2f) == 1);
        check("plan repair: the one that ends where the route goes on", SeamMath.Pick(fan, P(0, 0), 2f, P(-29, 31)) == 2);

        // Going north (z falls), right is +x.
        check("plan repair: right of the way is right", MathF.Abs(SeamMath.Aside(P(0, 0), P(0, -10), P(4.5f, -30)) - 4.5f) < 0.01f);
        check("plan repair: metres along the way are not sideways", MathF.Abs(SeamMath.Aside(P(0, 0), P(0, -10), P(0, -17))) < 0.01f);

        check("plan repair: starts again on a path under the truck", SeamMath.OnIt(P(0, 0), P(0, 1), P(1.5f, 0), new Vector3(0.2f, 0, 1)));
        check("plan repair: not on one 3 m aside", !SeamMath.OnIt(P(0, 0), P(0, 1), P(3, 0), P(0, 1)));
        check("plan repair: not on one that crosses", !SeamMath.OnIt(P(0, 0), P(0, 1), P(0, 0), P(1, 1)));
        check("plan repair: not on one that comes the other way", !SeamMath.OnIt(P(0, 0), P(0, 1), P(0, 0), P(0, -1)));
        check("plan repair: not on the bridge above", !SeamMath.OnIt(P(0, 0), P(0, 1), new Vector3(0, 6, 0), P(0, 1)));
    }
}
