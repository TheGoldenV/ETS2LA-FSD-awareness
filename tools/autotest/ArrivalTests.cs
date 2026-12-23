using System.Numerics;
using Autonomy;

/// <summary>
///  Finding the way to a spot, pressing Enter there, and watching fuel and sleep. Ways are judged apart from the planner: a
///  separate little rig drives them, wheel and speed as the helper asks, and is held against every solid column on each step.
/// </summary>
static class ArrivalTests
{
    // Metres, "ahead" is north (z falls), "right" is east.
    static Vector2 P(float right, float ahead) => new(right, -ahead);
    static Vector3 V(float right, float ahead) => new(right, 0f, -ahead);

    static MapSpot Spot(float right, float ahead, SpotKind kind = SpotKind.Delivery, ulong uid = 7) =>
        new(kind, V(right, ahead), new Vector3(0, 0, -1), 3f, "stokes, stuttgart", uid, "stokes", "stuttgart");

    static RigPart Truck(Vector2 origin, float angle = 0f) => new(origin, angle, 3f, -2.9f, -1.3f, -1.9f, 2.55f);

    /// <summary>A trailer hitched to the part before it, at an angle.</summary>
    static RigPart Trailer(RigPart puller, float angle, float hitchAt)
    {
        Vector2 hitch = puller.Origin + puller.Forward * hitchAt;
        var t = new RigPart(Vector2.Zero, angle, 5.6f, -7f, 4.2f, -3.5f, 2.55f);
        return t with { Origin = hitch - t.Forward * t.Hook };
    }

    static RigPart[] Solo(float right = 0f, float ahead = 0f, float angle = 0f) => new[] { Truck(P(right, ahead), angle) };
    static RigPart[] Semi(float right = 0f, float ahead = 0f) { var t = Truck(P(right, ahead)); return new[] { t, Trailer(t, 0f, t.Hook) }; }

    static IEnumerable<Column> Wall(float r0, float a0, float r1, float a1)
    {
        Vector2 p = P(r0, a0), q = P(r1, a1);
        int n = Math.Max(1, (int)(Vector2.Distance(p, q) / 0.08f));
        for (int i = 0; i <= n; i++) { var c = Vector2.Lerp(p, q, (float)i / n); yield return new Column(c.X, c.Y, 0f, 2.5f); }
    }
    static ObstacleField Field(params IEnumerable<Column>[] walls) => new(walls.SelectMany(w => w));
    static IEnumerable<Column> Block(float r0, float a0, float r1, float a1) => Wall(r0, a0, r1, a0).Concat(Wall(r1, a0, r1, a1)).Concat(Wall(r1, a1, r0, a1)).Concat(Wall(r0, a1, r0, a0));

    static bool Touches(IEnumerable<Box> boxes, ObstacleField field, float margin = 0f) => boxes.Any(b => field.Hits(b, 0f, margin));

    static float Closest(ApproachPlan plan, MapSpot spot) => plan.Line.Min(p => Vector2.Distance(new(p.X, p.Z), spot.Flat));

    /// <summary>A rig that is driven in 20 ms steps. Its wheel and its speed lag behind what is asked, as a real one's do.</summary>
    sealed class Driver
    {
        public RigPart[] Rig;
        public float Speed, Bend;
        public double Now = 100;
        public Driver(RigPart[] rig) => Rig = rig;

        public void Go(float? speed, float? bend, float dt = 0.02f)
        {
            Now += dt;
            float want = speed ?? 0f;
            Speed += Math.Clamp(want - Speed, -1.5f * dt, 0.8f * dt);
            Bend += Math.Clamp((bend ?? 0f) - Bend, -0.12f * dt, 0.12f * dt);   // lock to lock in some 2.5 s
            var t = Rig[0];
            Vector2 axle = t.Origin + t.Forward * t.Axle;
            float angle = t.Angle - Bend * Speed * dt;       // to the right the game's angle falls
            axle += new Vector2(-MathF.Sin(angle), -MathF.Cos(angle)) * Speed * dt;
            Rig[0] = t with { Angle = angle, Origin = axle - new Vector2(-MathF.Sin(angle), -MathF.Cos(angle)) * t.Axle };
            for (int i = 1; i < Rig.Length; i++)
            {
                var u = Rig[i];
                Vector2 hitch = Rig[i - 1].Origin + Rig[i - 1].Forward * Rig[i - 1].Hook, tail = u.Origin + u.Forward * u.Axle;
                Vector2 f = Vector2.Normalize(hitch - tail);
                Rig[i] = u with { Angle = MathF.Atan2(-f.X, -f.Y), Origin = hitch - f * u.Hook };
            }
        }
    }

    sealed record Drive(bool Touched, bool Pressed, float Gap, float Fastest, ArrivalOut Last, Driver Driver);

    /// <summary>Plans, then lets the helper drive until it presses Enter for the first time (or a minute and a half is over).</summary>
    static Drive Run(RigPart[] rig, MapSpot spot, ObstacleField field, ApproachPlan plan)
    {
        var d = new Driver(rig.ToArray());
        var helper = new ArrivalHelper();
        helper.Begin(spot, "job");
        helper.Use(plan);
        bool touched = false;
        float fastest = 0f;
        ArrivalOut o = default;
        for (int i = 0; i < 4500; i++)
        {
            o = helper.Step(new(d.Now, d.Rig[0], d.Speed, false, 60, "job", true));
            if (o.Press || o.Replan) break;
            d.Go(o.Speed, o.Bend);
            fastest = MathF.Max(fastest, d.Speed);
            touched |= Touches(d.Rig.Select(p => p.Box), field);
        }
        return new(touched, o.Press, Vector2.Distance(d.Rig[0].Nose, spot.Flat), fastest, o, d);
    }

    static void Planner(Action<string, bool> check)
    {
        var open = ObstacleField.Empty;
        {
            var spot = Spot(0, 40);
            var (plan, _) = ApproachPlanner.Plan(Solo(), 0f, spot, open);
            check("In an open yard it drives straight to a spot straight ahead", plan != null && plan.Line.All(p => MathF.Abs(p.X) < 0.3f));
            check("The nose stops one metre past the spot", plan != null && MathF.Abs(plan.StopAt - 38f) < 0.8f);
            check("The planned speed is nil at the stop, and never more than a walk-and-a-half before it",
                  plan != null && plan.Speeds.Zip(plan.Along).All(s => s.First <= 4.01f && (s.Second < plan.StopAt || s.First == 0f)));
            check("It never plans to brake harder than softly",
                  plan != null && Enumerable.Range(0, plan.Speeds.Length - 1).All(i => plan.Speeds[i] * plan.Speeds[i] - plan.Speeds[i + 1] * plan.Speeds[i + 1] <= 2f * 0.65f * 0.5f + 0.02f));
        }
        {
            var spot = Spot(14, 34);
            var (plan, _) = ApproachPlanner.Plan(Semi(), 0f, spot, open);
            check("With a trailer it reaches a spot off to the side", plan != null && Closest(plan, spot) < 0.8f);
            check("Its bends stay within what a truck can steer", plan != null && plan.Bends.All(b => MathF.Abs(b) <= 0.111f));
            var (left, _) = ApproachPlanner.Plan(Semi(), 0f, Spot(-14, 34), open);
            check("Left works the same as right", left != null && plan != null && MathF.Abs(left.Length - plan.Length) < 2f && left.Bends.Average() < 0f && plan.Bends.Average() > 0f);
        }
        {
            // A fence with one 6 m gate, not in line with the truck.
            var field = Field(Wall(-40, 20, 5, 20), Wall(11, 20, 50, 20));
            var spot = Spot(2, 55);
            var rig = Semi();
            var (plan, why) = ApproachPlanner.Plan(rig, 0f, spot, field);
            check("It goes round to the gate of a fenced yard " + why, plan != null && Closest(plan, spot) < 0.8f);
            check("Nothing of the rig it draws touches the fence", plan != null && plan.Swept.All(b => !Touches(b, field)));
            if (plan != null)
            {
                var d = Run(rig, spot, field, plan);
                check("Driven for real, with a slow wheel, the rig comes through the gate without touching", !d.Touched);
                check($"and it stands inside the mark when it presses Enter (nose {d.Gap:0.0} m from it)", d.Pressed && d.Gap < 3f);
                check("and it never went faster than 4 m/s", d.Fastest <= 4.05f);
            }
        }
        {
            var field = Field(Block(-12, 30, 12, 54));
            var (plan, why) = ApproachPlanner.Plan(Solo(), 0f, Spot(0, 42), field);
            check("A spot walled in on all sides gets no way in, and it says so", plan == null && why.Length > 0);
            (plan, why) = ApproachPlanner.Plan(Solo(), 0f, Spot(0, 40), Field(Block(-1, 39, 1, 41), Wall(-1, 40, 1, 40)));
            check("A spot inside something solid is told apart from having no way in", plan == null && why == "the spot itself is blocked");
        }
        {
            // An alley 7.8 m wide with a right-angled corner. On paper the truck, turning as sharply as it may (9.1 m at the rear axle), needs
            // 6.4 m with 25 cm of air on both sides (the planner's short arcs take about a metre more); its trailer runs well inside of that.
            var field = Field(Wall(-3.9f, -20, -3.9f, 27.8f), Wall(-3.9f, 27.8f, 45, 27.8f), Wall(3.9f, -20, 3.9f, 20), Wall(3.9f, 20, 45, 20));
            var spot = Spot(30, 23.9f);
            var (solo, _) = ApproachPlanner.Plan(Solo(), 0f, spot, field);
            var (semi, _) = ApproachPlanner.Plan(Semi(), 0f, spot, field);
            check("The truck alone gets round a tight corner", solo != null && solo.Swept.All(b => !Touches(b, field)));
            check("The same corner is refused with a long trailer, which would cut it", semi == null);
        }
        {
            var field = Field(Wall(-3, -30, -3, 60), Wall(3, -30, 3, 60));
            var (plan, _) = ApproachPlanner.Plan(Semi(), 0f, Spot(0, -15), field);
            check("It does not reverse: a spot behind it in an alley gets no way", plan == null);
        }
        {
            var spot = Spot(0, 50);
            var parked = new[] { new Box(P(0, 25), new Vector2(0, -1), 7f, 1.3f) };
            var (plan, _) = ApproachPlanner.Plan(Solo(), 0f, spot, open, null, parked);
            check("It goes round a parked trailer that is not in the map", plan != null && plan.Line.Where(p => p.Z < -18 && p.Z > -32).All(p => MathF.Abs(p.X) > 2.5f));
        }
        {
            // A yard road that swings out to the left on its way to the spot.
            var lane = Enumerable.Range(0, 51).Select(i => V(-4f * MathF.Sin(i / 50f * MathF.PI), i)).ToArray();
            var spot = Spot(0, 50);
            var (free, _) = ApproachPlanner.Plan(Solo(), 0f, spot, open);
            var (kept, _) = ApproachPlanner.Plan(Solo(), 0f, spot, open, new[] { lane });
            check("Where the yard has lanes it leans towards them", free != null && kept != null && kept.Line.Min(p => p.X) < free.Line.Min(p => p.X) - 1f);
        }
        check("From far away it does not even try", ApproachPlanner.Plan(Solo(), 0f, Spot(0, 300), open).Plan == null);
        {
            // Standing 20 cm beside a wall, as at a kerbside.
            var field = Field(Wall(1.5f, -20, 1.5f, 12));
            var (plan, _) = ApproachPlanner.Plan(Semi(), 0f, Spot(-4, 45), field);
            check("Standing right beside a wall it still finds the way out", plan != null && plan.Swept.All(b => !Touches(b, field)));
        }
        {
            // Twenty yards with things strewn about: what it plans, the separate rig must be able to drive.
            var dice = new Random(5);
            int planned = 0, touched = 0, arrived = 0;
            for (int n = 0; n < 20; n++)
            {
                var spot = Spot(dice.Next(-20, 21), dice.Next(35, 60));
                var walls = new List<IEnumerable<Column>>();
                for (int k = 0; k < 6; k++)
                {
                    float r = dice.Next(-28, 28), a = dice.Next(14, 60);
                    if (Vector2.Distance(P(r + 2, a + 2), spot.Flat) > 8f) walls.Add(Block(r, a, r + dice.Next(1, 6), a + dice.Next(1, 6)));
                }
                var field = Field(walls.ToArray());
                var rig = Semi();
                var (plan, _) = ApproachPlanner.Plan(rig, 0f, spot, field);
                if (plan == null) continue;
                planned++;
                var d = Run(rig, spot, field, plan);
                if (d.Touched) touched++;
                if (d.Pressed && d.Gap < 3f) arrived++;
            }
            check($"In 20 made-up yards it finds a way in most of them ({planned})", planned >= 14);
            check($"and driving those ways touches nothing ({touched} did)", touched == 0);
            check($"and all of them end inside the mark ({arrived} of {planned})", arrived == planned);
        }
    }

    // ---------------------------------------------------------------- pressing Enter

    /// <summary>A truck you parked yourself, its nose this far past the mark; every step is a tenth of a second.</summary>
    sealed class Stand
    {
        public readonly ArrivalHelper Helper;
        public double Now = 50, Touched = -100;
        public float Speed, Past = 0.5f;
        public bool Paused, Loaded = true;
        public string Leg = "a>b loaded";
        public readonly List<double> Presses = new();
        public ArrivalOut Out;
        public Stand(SpotKind kind = SpotKind.Delivery, ArrivalRules? rules = null, bool arrived = true) { Helper = new(rules); Helper.Begin(Spot(0, 20, kind), Leg); if (arrived) Helper.Step(new(Now, Truck(P(0, -20)), 5f, false, 100, Leg, Loaded)); }
        public Stand For(double seconds)
        {
            for (int i = 0; i < (int)Math.Round(seconds * 10); i++)
            {
                Now += 0.1;
                Out = Helper.Step(new(Now, Truck(P(0, 20 + Past - 3f)), Speed, Paused, Now - Touched, Leg, Loaded));
                if (Out.Press) Presses.Add(Now);
            }
            return this;
        }
    }

    static void Pressing(Action<string, bool> check)
    {
        {
            var s = new Stand { Speed = 1f }.For(5);
            check("It does not press Enter while rolling over the mark", s.Presses.Count == 0);
            s.Speed = 0f; s.For(0.4);
            check("nor in the first moment of standing", s.Presses.Count == 0);
            s.For(1);
            check("Standing on the mark it presses Enter, once", s.Presses.Count == 1);
            s.For(1.5);
            check("and then gives the game time", s.Presses.Count == 1);
            s.For(20);
            check("With no answer it tries three times in all, three seconds apart", s.Presses.Count == 3 && s.Presses.Zip(s.Presses.Skip(1)).All(p => p.Second - p.First >= 2.99));
            check("and then hands over with a word", s.Out.Phase == ArrivalPhase.Done && s.Out.Speed == null && s.Out.Status.Contains("yourself"));
        }
        {
            var s = new Stand { Past = 9f }.For(10);
            check("It does not press Enter next to the mark", s.Presses.Count == 0 && s.Out.Phase == ArrivalPhase.Yours);
        }
        {
            var s = new Stand();
            for (int i = 0; i < 10; i++) { s.Touched = s.Now + 0.1; s.For(1); }
            check("It never presses while your hands are on the controls", s.Presses.Count == 0);
            double let = s.Touched;
            s.For(4);
            check("only two seconds after you let go", s.Presses.Count == 1 && s.Presses[0] - let >= 1.99);
        }
        {
            var s = new Stand().For(1);
            s.Paused = true; s.For(8);
            check("The game's menu opening ends it: no Enter into the menu", s.Presses.Count == 1);
            check("and it says what is left to do", s.Out.Phase == ArrivalPhase.Done && s.Out.Status.Contains("park it yourself"));
            s.Paused = false; s.For(30);
            check("nor afterwards, when Enter would skip the parking", s.Presses.Count == 1);
            check("The same mark is not taken up again on the same job", !s.Helper.Begin(Spot(0, 20), s.Leg));
            check("but it is on the next job", s.Helper.Begin(Spot(0, 20), "c>b loaded"));
        }
        {
            var s = new Stand { Paused = true }.For(5);
            s.Paused = false; s.For(10);
            check("A menu that was open on the mark before it pressed counts as the game's question", s.Presses.Count == 0);
        }
        {
            var s = new Stand { Past = -25f, Paused = true }.For(5);
            s.Paused = false; s.Past = 0.5f; s.For(2);
            check("Pausing on the way there does not end it", s.Presses.Count == 1);
        }
        {
            var s = new Stand().For(1);
            s.Leg = "a>b delivered"; s.For(20);
            check("Once the job is delivered it keeps its hands off", s.Presses.Count == 1 && s.Out.Phase == ArrivalPhase.Done);
        }
        {
            var s = new Stand(arrived: false).For(20);
            check("Switched on when you already stand there it does not press: you may have chosen before", s.Presses.Count == 0 && s.Out.Status.Contains("Press Enter yourself"));
        }
        foreach (var kind in new[] { SpotKind.Fuel, SpotKind.Service, SpotKind.GarageBuy, SpotKind.Ferry, SpotKind.Train })
        {
            check($"It never pays on its own: {kind}", new Stand(kind).For(20).Presses.Count == 0);
            check($"unless you allow it: {kind}", new Stand(kind, new() { AllowPaid = true }).For(1).Presses.Count == 1);
        }
        foreach (var kind in new[] { SpotKind.Dealer, SpotKind.Recruitment, SpotKind.Rest, SpotKind.UnloadBay, SpotKind.LoadBay, SpotKind.Garage, SpotKind.WeighStation, SpotKind.Barrier })
            check($"It opens no other menus on its own, not even with paying allowed: {kind}", new Stand(kind, new() { AllowPaid = true }).For(20).Presses.Count == 0);
        {
            var s = new Stand { Loaded = false }.For(20);
            check("On a company's mark without cargo to deliver it does not press: that would open the job list", s.Presses.Count == 0 && s.Out.Phase == ArrivalPhase.Standing);
            s.Leg = "a>b loaded, other job"; s.Loaded = true; s.For(20);
            check("nor when the cargo is hitched up right there", s.Presses.Count == 0);
        }
        {
            // As recorded on 22 December: a toll with a range of 7 m did not answer with the nose 6.3 m before it, but did 7 m further on.
            var h = new ArrivalHelper();
            h.Begin(Spot(0, 40, SpotKind.Toll) with { Radius = 7f }, "");
            ArrivalOut At(double now, float nose, float speed) => h.Step(new(now, Truck(P(0, nose - 3f)), speed, false, 60, "", false));
            At(1, 10f, 3f);
            bool early = Enumerable.Range(0, 100).Any(i => At(2 + i * 0.1, 40f - 6.3f, 0f).Press);
            At(13, 38f, 1f);
            bool there = Enumerable.Range(0, 20).Any(i => At(14 + i * 0.1, 40.7f, 0f).Press);
            check("A toll is not pressed for from where the game did not answer", !early);
            check("but from where it did", there);
        }
        check("A toll is pressed for like a delivery", new Stand(SpotKind.Toll).For(1).Presses.Count == 1);
        check("With nothing to do it says and does nothing", new ArrivalHelper().Step(new(1, Truck(P(0, 0)), 0f, false, 60, "", false)) is { Phase: ArrivalPhase.Idle, Press: false, Speed: null, Status: "" });
    }

    static void Driving(Action<string, bool> check)
    {
        var spot = Spot(3, 40);
        var plan = ApproachPlanner.Plan(Semi(), 0f, spot, ObstacleField.Empty).Plan;
        check("(a plan to drive)", plan != null);
        if (plan == null) return;
        {
            // The game never answers: watch where it stands at each press.
            var d = new Driver(Semi());
            var h = new ArrivalHelper();
            h.Begin(spot, "job"); h.Use(plan);
            var at = new List<float>();
            ArrivalOut o = default;
            for (int i = 0; i < 6000 && o.Phase != ArrivalPhase.Done; i++)
            {
                o = h.Step(new(d.Now, d.Rig[0], d.Speed, false, 60, "job", true));
                if (o.Press) at.Add(plan.Locate(d.Rig[0].Nose).Along);
                d.Go(o.Speed, o.Bend);
            }
            check($"Without an answer it creeps on about a metre before each new try ({string.Join(", ", at.Select(a => a.ToString("0.0")))})",
                  at.Count == 3 && at[1] - at[0] is > 0.5f and < 1.6f && at[2] - at[1] is > 0.5f and < 1.6f);
            check("and lets go of wheel and pedals in the end", o is { Phase: ArrivalPhase.Done, Speed: null, Bend: null });
        }
        {
            var h = new ArrivalHelper();
            h.Begin(spot, "job"); h.Use(plan);
            var t = Semi()[0];
            check("Hands off, it drives", h.Step(new(1, t, 0f, false, 5, "job", true)) is { Phase: ArrivalPhase.Driving, Speed: > 0f, Bend: not null });
            check("Touch the controls and it is yours at once", h.Step(new(1.1, t, 1f, false, 0, "job", true)) is { Phase: ArrivalPhase.Yours, Speed: null, Bend: null });
            check("and stays yours", h.Step(new(20, t, 1f, false, 18, "job", true)) is { Phase: ArrivalPhase.Yours, Speed: null });
            h.Use(plan);
            check("until you let it drive again", h.Step(new(21, t, 1f, false, 19, "job", true)).Phase == ArrivalPhase.Driving);
            var aside = t with { Origin = t.Origin + new Vector2(-3f, 0f) };
            check("Three metres off its line it stops and asks for a new way", h.Step(new(22, aside, 1f, false, 20, "job", true)) is { Replan: true, Speed: 0f });
        }
        {
            var h = new ArrivalHelper();
            h.Begin(spot, "job"); h.Use(null);
            check("With no way in it leaves the driving to you and says what it can still do", h.Step(new(1, Semi()[0], 2f, false, 60, "job", true)) is { Speed: null, Bend: null } o && o.Status.Contains("I press Enter"));
        }
        check("Left of the line it steers right, right of it left",
              plan.Steer(Truck(P(-1.5f, 0))) > plan.Steer(Truck(P(0, 0))) && plan.Steer(Truck(P(1.5f, 0))) < plan.Steer(Truck(P(0, 0))));
    }

    // ---------------------------------------------------------------- the trip

    static RouteStop Stop(SpotKind kind, float km, bool across = false) => new(Spot(0, km * 1000, kind, (ulong)(km * 10) + (ulong)kind), km, across ? -60f : 60f, across);

    static void Trip(Action<string, bool> check)
    {
        TripView Fuel(float range, float route) => new(range * 0.3f, 0.3f, range, route, route, null);
        {
            var o = new TripAdvisor().Step(Fuel(600, 300), new[] { Stop(SpotKind.Fuel, 50) });
            check("Enough fuel for the trip: not a word", o is { Fuel: "", Rest: "", Say: null, FuelAt: null });
            o = new TripAdvisor().Step(Fuel(700, 900), new[] { Stop(SpotKind.Fuel, 50), Stop(SpotKind.Fuel, 500) });
            check("A tank that will not last, but with plenty of time to stop: still quiet", o is { Fuel: "", Say: null });
        }
        {
            var a = new TripAdvisor();
            var stops = new[] { Stop(SpotKind.Fuel, 84), Stop(SpotKind.Fuel, 140), Stop(SpotKind.Fuel, 190), Stop(SpotKind.Fuel, 300) };
            var o = a.Step(Fuel(212, 600), stops);
            check("It tells the next station and the last one in reach", o.Fuel == "Fuel for 212 km. Next station on your route in 84 km, last one before you run dry in 190 km.");
            check("and says so aloud", o.Say == o.Fuel && o.FuelAt?.Ahead == 190);
            check("but only once", a.Step(Fuel(210, 598), stops).Say == null);
            var late = new[] { Stop(SpotKind.Fuel, 12) };
            check("The last chance is worth another word", a.Step(Fuel(34, 420), late).Say is { } s && s.Contains("only station") && s.Contains("12 km"));
            check("After filling up it is quiet again", a.Step(Fuel(900, 410), late) is { Fuel: "", Say: null });
            check("and speaks up again the next time", a.Step(Fuel(150, 400), stops).Say != null);
        }
        {
            var o = new TripAdvisor().Step(Fuel(60, 300), new[] { Stop(SpotKind.Fuel, 58), Stop(SpotKind.Fuel, 120) });
            check("A station at the very end of the tank does not count as in reach", o.FuelAt == null && o.Fuel.Contains("No station"));
            o = new TripAdvisor().Step(Fuel(200, 300), new[] { Stop(SpotKind.Fuel, 40, true), Stop(SpotKind.Fuel, 100) });
            check("A station across the motorway is not counted on", o.Fuel.Contains("only station") && o.Fuel.Contains("100 km"));
            o = new TripAdvisor().Step(new(90f, 0.5f, 400f, 300f, 300f, null), new[] { Stop(SpotKind.Fuel, 100) });
            check("When the game's range is rosier than litres over use, it believes the litres", o.Fuel.StartsWith("Fuel for 180 km"));
            o = new TripAdvisor().Step(new(100f, 0f, 0f, 300f, 300f, null), Array.Empty<RouteStop>());
            check("With no numbers yet it says nothing", o is { Fuel: "", Say: null });
            o = new TripAdvisor().Step(Fuel(5, 0), Array.Empty<RouteStop>());
            check("Without a route it says nothing", o is { Fuel: "", Say: null });
        }
        {
            // 600 km in 600 minutes: a minute a kilometre.
            TripView Tired(float due) => new(300f, 0.3f, 1000f, 600f, 600f, due);
            var stops = new[] { Stop(SpotKind.Rest, 35), Stop(SpotKind.Rest, 65), Stop(SpotKind.Rest, 200) };
            var o = new TripAdvisor().Step(Tired(80), stops);
            check("The same for sleep, in time", o.Rest == "Rest due in 1 h 20 min. Next parking on your route in 35 min, last one before you must sleep in 1 h 5 min." && o.Say == o.Rest);
            check("Arriving before sleep is due: not a word", new TripAdvisor().Step(Tired(650), stops) is { Rest: "", Say: null });
            check("Sleep that is due before any parking is said plainly", new TripAdvisor().Step(Tired(30), new[] { Stop(SpotKind.Rest, 200) }).Rest.Contains("only in 3 h 20 min"));
            check("Sleep that is overdue too", new TripAdvisor().Step(Tired(-20), stops).Rest.StartsWith("You should have slept already"));
            check("With tiredness switched off it never mentions it", new TripAdvisor().Step(Tired(10) with { RestIn = null }, stops) is { Rest: "", Say: null });
        }
        {
            var stops = new[] { Stop(SpotKind.Fuel, 40), Stop(SpotKind.Fuel, 70), Stop(SpotKind.Rest, 70.3f), Stop(SpotKind.Fuel, 90) };
            var o = new TripAdvisor().Step(new(45f, 0.3f, 150f, 600f, 600f, 100f), stops);
            check("Tired and thirsty: it finds the one stop that does both", o.Both?.Ahead == 70 && o.Say!.Contains("One stop does both: 70 km"));
        }
    }

    static void Route(Action<string, bool> check)
    {
        // 30 km north, one node per 300 m; what the game calls the distance is 1.5 times that here.
        var route = Enumerable.Range(0, 101).Select(i => (V(0, i * 300f), (100 - i) * 450f)).ToList();
        MapSpot S(ulong uid, SpotKind kind, float right, float ahead) => Spot(right, ahead, kind, uid);
        var index = new SpotIndex(new[]
        {
            S(1, SpotKind.Fuel, 60, 9000), S(2, SpotKind.Fuel, 66, 9008), S(3, SpotKind.Fuel, 72, 9016),   // one station, three pumps
            S(4, SpotKind.Fuel, -70, 9000), S(5, SpotKind.Rest, 80, 15000), S(6, SpotKind.Fuel, 900, 12000),
            S(7, SpotKind.Fuel, 60, 1000), S(8, SpotKind.Dealer, 40, 9100), S(9, SpotKind.Delivery, 0, 29000), S(10, SpotKind.UnloadBay, 10, 29010) with { Level = 3 },
            S(11, SpotKind.UnloadBay, 14, 29010) with { Level = 1 }, S(12, SpotKind.LoadBay, 18, 29010) with { Level = 1 },
        });
        var stops = index.AlongRoute(route, P(0, 3000), 270f);
        check("Services along the route come in order, one per station", stops.Select(s => s.Spot.Uid).SequenceEqual(new ulong[] { 1, 4, 5 }) || stops.Select(s => s.Spot.Uid).SequenceEqual(new ulong[] { 4, 1, 5 }));
        check("with distances in the units the dashboard uses", stops.Count == 3 && MathF.Abs(stops.First(s => s.Spot.Uid == 1).Ahead - 60f) < 0.5f && MathF.Abs(stops[2].Ahead - 120f) < 0.5f);
        check("One on the other side of the road is marked as such", stops.First(s => s.Spot.Uid == 4).Across && !stops.First(s => s.Spot.Uid == 1).Across);
        check("which is the right side where they drive on the left", index.AlongRoute(route, P(0, 3000), 270f, leftHand: true).First(s => s.Spot.Uid == 1).Across);
        check("The order the entries come in does not matter", index.AlongRoute(Enumerable.Reverse(route), P(0, 3000), 270f).SequenceEqual(stops));
        check("Without a route there is nothing along it", index.AlongRoute(Array.Empty<(Vector3, float)>(), P(0, 0), 270f).Count == 0);
        check("Far away from the route it does not guess", index.AlongRoute(route, P(5000, 3000), 270f).Count == 0);
        var ferry = route.Where((_, i) => i is < 20 or > 40).ToList();
        check("Nothing is offered in the middle of a ferry crossing", !index.AlongRoute(ferry, P(0, 3000), 270f).Any(s => s.Spot.Uid is 1 or 4));

        check("A company is found by the names telemetry uses", index.Delivery("stokes", "stuttgart")?.Uid == 9);
        check("An unknown one is not", index.Delivery("stokes", "paris") == null && index.Delivery(null, null) == null);
        check("Its parking bays come easy ones first, without the pickup bays", index.Bays("stokes", "stuttgart").Select(b => b.Uid).SequenceEqual(new ulong[] { 11, 10 }));
        check("Nearby spots come nearest first", index.Near(P(60, 9000), 50f, SpotKind.Fuel).Select(s => s.Uid).SequenceEqual(new ulong[] { 1, 2, 3 }));

        string file = Path.Combine(Path.GetTempPath(), $"spots-test-{Guid.NewGuid():N}.json");
        try
        {
            index.Save(file, "1.60|europe");
            var again = SpotIndex.Load(file, "1.60|europe");
            check("What it saves it reads back the same", again != null && again.All.SequenceEqual(index.All));
            check("A file from another game version is not used", SpotIndex.Load(file, "1.61|europe") == null);
            File.WriteAllText(file, File.ReadAllText(file)[..200]);
            check("nor a broken one", SpotIndex.Load(file, "1.60|europe") == null);
        }
        finally { File.Delete(file); }
        check("nor one that is not there", SpotIndex.Load(file, "1.60|europe") == null);
    }

    public static void Run(Action<string, bool> check)
    {
        Planner(check);
        Pressing(check);
        Driving(check);
        Trip(check);
        Route(check);
    }
}
