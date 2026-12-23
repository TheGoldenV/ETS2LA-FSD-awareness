using System.Numerics;
using Autonomy;

/// <summary>Seeing round corners, hills, bends with a load, small courtesies, how sure it is, and arriving on green.</summary>
static class BrainsTests
{
    public static void Run(Action<string, bool> check)
    {
        Sight(check);
        Hills(check);
        Bends(check);
        Manners(check);
        Sure(check);
        Lights(check);
    }

    // ---- Sightline -------------------------------------------------------------------------------------------------

    // Walls as columns every 10 cm, from the road up to 6 m.
    static IEnumerable<Column> Wall(float x0, float z0, float x1, float z1, float high = 6f)
    {
        float len = Vector2.Distance(new(x0, z0), new(x1, z1));
        for (float s = 0; s <= len; s += 0.1f) yield return new Column(x0 + (x1 - x0) * s / len, z0 + (z1 - z0) * s / len, 0f, high);
    }

    static List<Vector3> Line(params (float X, float Z)[] p) => p.Select(q => new Vector3(q.X, 0, q.Z)).ToList();

    static void Sight(Action<string, bool> check)
    {
        // The truck drives north (z falls) along x = 0; the crossing road runs along z = -20, its near edge at z = -16.
        var path = Line((0, 0), (0, -80));
        Arm left = new(Line((0, -20), (-150, -20)), true, 14f, 20f), right = new(Line((0, -18), (150, -18)), false, 14f, 18f);
        var both = new[] { left, right };

        var open = new Sightline(ObstacleField.Empty).Crossing(path, both, 16f, 3f, 16f)!;
        check("sight: with nothing in the way it sees enough and does not hold back", open.Creep == 0f && open.Cap > 900f && open.Left >= open.Needed && open.Right >= open.Needed);

        // A house on the left corner, 4 m from the truck's lane and 3 m from the crossing road.
        var house = new ObstacleField(Wall(-4, -13, -40, -13).Concat(Wall(-4, -13, -4, 10)));
        var blind = new Sightline(house).Crossing(path, both, 16f, 3f, 16f)!;
        check($"sight: a house on the corner hides the road on the left ({blind.Left:F0} of {blind.Needed:F0} m), not on the right", blind.Left < 25f && blind.Right >= blind.Needed && blind.Reason.Contains("left"));
        check($"sight: it says how far to creep, short of the crossing road ({blind.Creep:F1} m)", blind.Creep is > 3f and < 16f);
        check($"sight: it rolls up slowly enough to stop there ({blind.Cap * 3.6f:F0} km/h)", blind.Cap < 11f && blind.Cap >= 1f);

        // Creeping on: the spot stays where it is in the world.
        var on = new Sightline(house).Crossing(Line((0, -4), (0, -80)), both, 12f, 2f, 16f)!;
        check($"sight: 4 m further on there are 4 m less to creep ({blind.Creep:F1}, {on.Creep:F1})", MathF.Abs(blind.Creep!.Value - on.Creep!.Value - 4f) < 1.1f);
        var there = new Sightline(house).Crossing(Line((0, -blind.Creep.Value - 0.5f), (0, -80)), both, 16f - blind.Creep.Value - 0.5f, 2f, 16f)!;
        check("sight: having crept that far it sees enough", there.Creep == 0f && there.Cap > 900f);

        var poles = new ObstacleField(Wall(-4, -14, -4, -14.3f).Concat(Wall(-9, -16.2f, -9.2f, -16.2f)).Concat(Wall(5, -15, 5, -15.2f)));
        check("sight: poles hide no car", new Sightline(poles).Crossing(path, both, 16f, 3f, 16f)!.Cap > 900f);
        check("sight: a crash barrier is looked over", new Sightline(new ObstacleField(Wall(-4, -13, -60, -13, 1.1f))).Crossing(path, both, 16f, 3f, 16f)!.Cap > 900f);

        var van = new Sightline(ObstacleField.Empty, new[] { new Box(new Vector2(6, -11), new Vector2(1, 0), 3f, 1.1f) }).Crossing(path, both, 16f, 3f, 16f)!;
        check($"sight: a van standing at the corner hides the right ({van.Right:F0} m)", van.Right < 40f && van.Creep is > 0f);

        var wall = new Sightline(new ObstacleField(Wall(-3, -15.5f, -60, -15.5f))).Crossing(path, both, 16f, 0f, 16f)!;
        check("sight: with no good view before the crossing it still lets the truck creep to the line", wall.Cap is > 1f and < 11f);
        // Right at the line and still blind: it may slow the truck down, never hold it there.
        var stuck = new[] { 1f, 0.4f, 0f, -0.8f }.Select(l => new Sightline(new ObstacleField(Wall(-3, -15.5f, -60, -15.5f))).Crossing(Line((0, l - 16f), (0, -80)), both, l, 0f, 16f)).ToList();
        check("sight: a corner that stays blind never holds the truck at the line", stuck.All(v => v == null || v.Cap >= 1f));

        // Its own way round a walled bend: 60 m radius, wall 3 m inside it.
        Vector3 P(float r, float a) => new(60 - r * MathF.Cos(a), 0, -r * MathF.Sin(a));
        var bend = Enumerable.Range(0, 60).Select(i => P(60, i * 0.025f)).ToList();
        var inside = new ObstacleField(Enumerable.Range(0, 900).Select(i => P(57, i * 0.0017f)).Select(p => new Column(p.X, p.Z, 0, 5)));
        var (cap, seen, _) = new Sightline(inside).Ahead(bend, 20f);
        check($"sight: round a walled bend it sees {seen:F0} m and holds back to {cap * 3.6f:F0} km/h", seen is > 20f and < 55f && cap < 20f);
        check("sight: the same bend without the wall is no reason to slow down", new Sightline(ObstacleField.Empty).Ahead(bend, 20f).Cap > 900f);

        // Side roads that must wait: only a really blind one counts, and never below 30 km/h.
        var gap = new ObstacleField(Wall(3, 5, 3, -17).Concat(Wall(3, -23, 3, -80)));
        var side = new[] { new Arm(Line((0, -20), (60, -20)), false, 8f, 20f) };
        var pass = new Sightline(gap).Passing(path, side);
        check($"sight: past a gap between houses right at the lane it eases off ({pass.Cap * 3.6f:F0} km/h), not to a crawl", pass.Cap is >= 30f / 3.6f and < 50f / 3.6f);
        check("sight: past an open side road it does not", new Sightline(ObstacleField.Empty).Passing(path, side).Cap > 900f);
    }

    // ---- Crest ------------------------------------------------------------------------------------------------------

    static List<Vector3> Road(float metres, Func<float, float> height) => Enumerable.Range(0, (int)(metres / 10) + 1).Select(i => new Vector3(0, height(i * 10f), -i * 10f)).ToList();
    // Up over 600 m, down over 600 m, starting so far on.
    static float Hill(float s, float from, float slope) => slope * MathF.Max(0, MathF.Min(s - from, 1200 - (s - from)));

    static void Hills(Action<string, bool> check)
    {
        const float set = 80 / 3.6f;
        var truck = Forces.For(20000);
        CrestOut After(Func<float, float> h, float v, float limit = 0, double seconds = 12)
        {
            var c = new Crest();
            CrestOut o = default;
            for (double t = 0; t <= seconds; t += 0.1) o = c.Step(t, Road(1600, h), v, set, limit, truck);
            return o;
        }
        var level = After(_ => 0f, set);
        check("crest: on the level it leaves the set speed alone", level.Offset == 0f && level.Reason == "");
        // 100 m before the top of a gentle climb, 600 m of 4 % down after it.
        var top = After(s => s < 100 ? 0.02f * s : 2f - 0.04f * MathF.Min(s - 100, 600), set);
        check($"crest: lifts off before the top ({top.Offset * 3.6f:+0.0;-0.0} km/h: {top.Reason})", top.Offset < -0.4f && top.Reason.Contains("easing off"));
        var down = After(s => -0.04f * MathF.Min(s, 700), set);
        check($"crest: says why it lets the truck run downhill ({down.Reason})", down.Offset > 0f && down.Reason.Contains("free speed"));
        // The offset runs a little ahead of the speed the truck has, so what counts is what it does on a real way down.
        var (fastest, asked) = Downhill(s => -0.04f * MathF.Min(s, 700), set, truck);
        check($"crest: lets it gain on the way down (up to {(fastest - set) * 3.6f:+0.0;-0.0} km/h)", fastest - set > 2f / 3.6f);
        check("crest: and with brakes that come on at the allowance it stays within that", fastest - set < 4.3f / 3.6f);
        check($"crest: never asks for more than 4 km/h over (at most {asked * 3.6f:+0.0;-0.0})", asked <= 4.01f / 3.6f && down.Offset <= 4.01f / 3.6f);
        check("crest: at the speed limit it adds nothing", After(s => -0.04f * MathF.Min(s, 700), set, limit: set).Offset <= 0f);
        var heavy = After(s => -0.06f * MathF.Min(s, 1500), set - 2f);
        check("crest: never more than 8 km/h under", After(s => 0.08f * s, set).Offset >= -8.01f / 3.6f && heavy.Offset <= 4.01f / 3.6f);
        check("crest: with traffic ahead it keeps out of it", new Crest().Step(0, Road(1600, s => -0.05f * s), set, set, 0, truck, busy: true).Offset == 0f);
        check("crest: a road known for only 200 m gives no advice", new Crest().Step(0, Road(200, s => -0.05f * s), set, set, 0, truck).Offset == 0f);

        // Over a rolling road: the same trip time must cost less work than plain cruise control.
        var hills = Road(12000, s => 12f * MathF.Sin(s / 260f) + 5f * MathF.Sin(s / 97f));
        var plain = Drive(hills, set, truck, null);
        var clever = Drive(hills, set, truck, new Crest());
        float lo = set * 0.8f, hi = set * 1.1f;
        for (int i = 0; i < 14; i++) { float m = (lo + hi) / 2; if (Drive(hills, m, truck, null).Time > clever.Time) lo = m; else hi = m; }
        var same = Drive(hills, (lo + hi) / 2, truck, null);
        check($"crest: over rolling hills it saves work at the same trip time ({(1 - clever.Work / same.Work) * 100:F1} %, against the set speed {(1 - clever.Work / plain.Work) * 100:F1} %)", clever.Work < same.Work * 0.98f);

        // Learning what the truck weighs, from a wrong start.
        var real = new Forces(15f, 0.12f, 6e-5f);
        var learner = new TruckLearner(Forces.Measured);
        float v = 20, s2 = 0;
        for (int i = 0; i < 9000; i++)
        {
            float t = i * 0.05f, y = 6f * MathF.Sin(s2 / 300f), slope = 6f / 300f * MathF.Cos(s2 / 300f), throttle = (i / 300 % 4) switch { 0 => 1f, 1 => 0.4f, 2 => 0f, _ => 0.7f };
            learner.Watch(t, v, new Vector2(0, -s2), y, throttle, 0f, 0f);
            v = Math.Clamp(v + real.Acceleration(v, slope, throttle) * 0.05f, 15f, 33f);
            s2 += v * 0.05f;
        }
        check($"crest: it learns a loaded truck's pull while driving ({learner.Now.Power:F1} for 15 W/kg after {learner.Seconds} s)", MathF.Abs(learner.Now.Power - 15f) < 2f);
    }

    // Rolls 700 m down a hill: the highest speed it reached and the most that was asked for.
    static (float Fastest, float Asked) Downhill(Func<float, float> height, float set, Forces truck)
    {
        var crest = new Crest();
        float s = 0, v = set, fastest = set, asked = 0;
        for (double t = 0; s < 650; t += 0.1)
        {
            float from = s, offset = crest.Step(t, Road(1600, x => height(from + x)), v, set, 0, truck).Offset;
            float slope = (height(s + 5) - height(s)) / 5f, free = truck.Acceleration(v, slope, 0), full = truck.Acceleration(v, slope, 1) - free;
            float push = Math.Clamp((set + offset - v) * 0.8f - free, 0, full), brake = v > set + MathF.Min(MathF.Max(offset, 0) + 0.55f, crest.Faster) ? 0.8f : 0;
            v += (free + push - brake) * 0.1f;
            s += v * 0.1f;
            (fastest, asked) = (MathF.Max(fastest, v), MathF.Max(asked, offset));
        }
        return (fastest, asked);
    }

    static (float Time, float Work) Drive(List<Vector3> road, float set, Forces truck, Crest? crest)
    {
        float s = 0, v = set, work = 0, offset = 0, t = 0;
        const float dt = 0.1f;
        double planned = -9;
        List<Vector3> ahead = new();
        while (s < 10 * (road.Count - 4))
        {
            int k = (int)(s / 10);
            float slope = (road[k + 1].Y - road[k].Y) / 10f;
            if (crest != null)
            {
                if (t - planned >= 1) { planned = t; ahead = road.Skip(k).Take(160).ToList(); }
                offset = crest.Step(t, ahead, v, set, 0, truck).Offset;
            }
            float free = truck.Acceleration(v, slope, 0), full = truck.Acceleration(v, slope, 1) - free, push = Math.Clamp((set + offset - v) * 0.8f - free, 0, full);
            float brake = push <= 0 && v > set + MathF.Max(offset, 0) + 0.55f ? 0.8f : 0;
            v = MathF.Max(3, v + (free + push - brake) * dt);
            s += v * dt;
            work += push * v * dt;
            t += dt;
        }
        return (t, work + 0.5f * (set * set - v * v));
    }

    // ---- TipOver ----------------------------------------------------------------------------------------------------

    static List<Vector2> Bend(float before, float radius, float degrees, float after = 120)
    {
        var r = new List<Vector2>();
        for (float s = 0; s < before; s += 5) r.Add(new(0, -s));
        for (float a = 0; a < degrees * MathF.PI / 180; a += 3 / radius) r.Add(new(radius - radius * MathF.Cos(a), -before - radius * MathF.Sin(a)));
        Vector2 way = new(MathF.Sin(degrees * MathF.PI / 180), -MathF.Cos(degrees * MathF.PI / 180)), end = r[^1];
        for (float s = 5; s < after; s += 5) r.Add(end + way * s);
        return r;
    }

    static void Bends(Action<string, bool> check)
    {
        Load none = default, steel = new(7000, 22000, 1.5f, "Steel coils"), usual = new(7000, 22000), fuel = new(7000, 22000, null, "Diesel"), high = new(7000, 22000, 2.6f);
        check($"tip: the higher the load the lower the safe pull ({TipOver.Safe(steel):F1}, {TipOver.Safe(usual):F1}, {TipOver.Safe(high):F1} m/s²)", TipOver.Safe(none) > TipOver.Safe(steel) && TipOver.Safe(steel) > TipOver.Safe(usual) && TipOver.Safe(usual) > TipOver.Safe(high));
        check("tip: a tank gets less than a box of the same weight", TipOver.Safe(fuel) < TipOver.Safe(usual) * 0.85f);
        check("tip: it always stays well under the tipping point", new[] { steel, usual, fuel, high }.All(l => TipOver.Safe(l) < 0.75f * TipOver.Tips(l)));
        check("tip: knows what moves by its name", new[] { "Diesel", "Sulfuric Acid", "milk", "olive_oil", "Livestock", "LPG", "Liquid Nitrogen", "used_oil" }.All(TipOver.Moves));
        check("tip: and what does not", !new[] { "Steel coils", "Boilers", "Tiles", "Gravel", "Excavator", "", "Foil", "Soil" }.Any(TipOver.Moves));

        var ramp = Bend(200, 60, 200);
        var a = TipOver.Plan(ramp, usual, 25f);
        check($"tip: a 60 m ramp with 22 t: {a.Bend?.Speed * 3.6f:F0} km/h, found at {a.Bend?.At:F0} m", a.Bend is { } b && MathF.Abs(b.Speed - MathF.Sqrt(TipOver.Safe(usual) * 60)) < 1.5f && b.At is > 175f and < 225f);
        check($"tip: 200 m before it there is still time ({a.Now * 3.6f:F0} km/h now)", a.Now is > 28f and < 36f && a.Reason == "");
        check("tip: too fast for it, it says which bend and why", TipOver.Plan(ramp, fuel, 34f).Reason is var r && r.Contains("km/h") && r.Contains("moves"));
        check("tip: the speed on the way falls no harder than asked", a.Speeds.Zip(a.Speeds.Skip(1)).All(p => p.First > 900 || p.First * p.First - p.Second * p.Second <= 2 * 2f * 2.5f + 0.1f));
        check("tip: a motorway bend is nothing, even with a tank", TipOver.Plan(Bend(100, 700, 60), fuel, 25f).Now > 25f);
        var change = Enumerable.Range(0, 80).Select(i => new Vector2(3.75f * Math.Clamp((i * 5 - 60) / 70f, 0, 1), -i * 5)).ToList();
        check("tip: a lane change in the line is no bend", TipOver.Plan(change, fuel, 25f).Now > 25f);
        check("tip: a street corner is found though it is short", TipOver.Plan(Bend(60, 12, 90), usual, 14f).Bend is { Speed: > 4f and < 9f });
        check("tip: no line, no opinion", TipOver.Plan(new List<Vector2>(), usual, 25f).Now > 900f);
    }

    // ---- Courtesy ---------------------------------------------------------------------------------------------------

    static void Manners(Action<string, bool> check)
    {
        // One scene: my speed and the others by time, 10 times a second. What it asked for, with times.
        static List<(double T, CourtesyOut Out)> Play(double seconds, Func<double, float> speed, Func<double, RoadUser[]> others, Func<double, int>? blinker = null, Func<double, int>? changing = null, float limit = 0, float bend = 0, bool wrong = false, float rig = 16)
        {
            var c = new Courtesy();
            var r = new List<(double, CourtesyOut)>();
            bool lit = false;
            for (double t = 0; t < seconds; t += 0.1)
            {
                var o = c.Step(new CourtesyView(t, speed(t), limit, rig, blinker?.Invoke(t) ?? 0, lit, changing?.Invoke(t) ?? 0, wrong, bend, others(t)));
                lit = o.Hazard ?? lit;
                r.Add((t, o));
            }
            return r;
        }
        static double? On(List<(double T, CourtesyOut Out)> r) => r.Where(x => x.Out.Hazard == true).Select(x => (double?)x.T).FirstOrDefault();
        static double? Off(List<(double T, CourtesyOut Out)> r) => On(r) is { } on ? r.Where(x => x.T > on && x.Out.Hazard == false).Select(x => (double?)x.T).FirstOrDefault() : null;

        // 90 km/h, from second 3 braking at 4 m/s² for a queue; my place by integration.
        static float Braking(double t) => (float)Math.Max(0, 25 - 4 * Math.Max(0, t - 3));
        static float Gone(double t) { float s = 0; for (double x = 0; x < t; x += 0.05) s += Braking(x) * 0.05f; return s; }
        float stop = Gone(12) + 8;
        RoadUser[] Queue(double t) => new[] { new RoadUser(1, stop - Gone(t) + 2, 0, 0, 4) };
        var alone = Play(30, Braking, Queue);
        check($"manners: hazard lights on when braking hard for a queue with nobody behind (at {On(alone):F1} s)", On(alone) is > 3 and < 6.5);
        // Someone arrives and stops behind at second 14.
        var joined = Play(30, Braking, t => Queue(t).Append(new RoadUser(2, (float)(-16 - 2 - 6 - Math.Max(0, 14 - t) * 20), 0, t < 14 ? 20 : 0, 4)).ToArray());
        check($"manners: off again once somebody has stopped behind (at {Off(joined):F1} s)", Off(joined) is > 13 and < 18);
        var followed = Play(30, Braking, t => Queue(t).Append(new RoadUser(2, -16 - 22, 0, Braking(t), 4)).ToArray());
        check("manners: no hazard lights with a car close behind that brakes along", On(followed) == null);
        check("manners: none in town", On(Play(30, Braking, Queue, limit: 50 / 3.6f)) == null);
        check("manners: none for a slow car ahead that keeps moving", On(Play(12, t => (float)Math.Max(15, 25 - 4 * Math.Max(0, t - 3)), t => new[] { new RoadUser(1, 40, 0, 15, 4) })) == null);
        check("manners: none while the indicator is on", On(Play(30, Braking, Queue, blinker: _ => 1)) == null);

        // Changing to the left between seconds 2 and 6; the car behind there drops from 100 to 80 km/h.
        static int Change(double t) => t is > 2 and < 6 ? -1 : 0;
        float Their(double t, bool gives) => gives ? (float)(28 - 1.7 * Math.Clamp(t - 2.5, 0, 3)) : 23f;
        float Behind(double t, bool gives) { double s = -16 - 25; for (double x = 0; x < t; x += 0.05) s += (Their(x, gives) - 23) * 0.05; return (float)s; }
        var thanked = Play(20, _ => 23f, t => new[] { new RoadUser(3, Behind(t, true), t < 5 ? -3.7f : 0f, Their(t, true), 4) }, Change, Change);
        double? from = On(thanked), to = Off(thanked);
        check($"manners: two blinks of thanks for making room, after the indicator is off ({from:F1} to {to:F1} s)", from is > 6 and < 8 && to - from is > 1.2 and < 2.0);
        check("manners: no thanks to a car that did nothing", On(Play(20, _ => 23f, t => new[] { new RoadUser(3, Behind(t, false), t < 5 ? -3.7f : 0f, 23f, 4) }, Change, Change)) == null);

        // Oncoming at 80 km/h from 200 m, mine the same.
        RoadUser[] Comes(double t, float side) => new[] { new RoadUser(4, (float)(200 - 44 * t), side, -22, 4) };
        var head = Play(4.4, _ => 22f, t => Comes(t, 0.3f));
        int flashes = head.Count(x => x.Out.Flash), horns = head.Count(x => x.Out.Horn);
        check($"manners: flashes at someone in my lane, then the horn when it gets close ({flashes}, {horns})", flashes is 1 or 2 && horns == 1 && head.First(x => x.Out.Flash).T < head.First(x => x.Out.Horn).T);
        check("manners: oncoming traffic in its own lane gets nothing", !Play(4.4, _ => 22f, t => Comes(t, -3.2f)).Any(x => x.Out.Flash || x.Out.Horn));
        check("manners: nor in a bend, where they only seem to be in mine", !Play(3, _ => 22f, t => Comes(t, 0.3f), bend: 1 / 150f).Any(x => x.Out.Flash || x.Out.Horn));
        check("manners: nor when I am the one on the wrong side", !Play(4.4, _ => 22f, t => Comes(t, 0.3f), wrong: true).Any(x => x.Out.Flash || x.Out.Horn));

        // The game stutters: everybody else seems to slow down at once, though the gaps do not change.
        var stutter = Play(10, t => t < 3 ? 21f : 16f, t => new[] { new RoadUser(1, 40, 0, t is > 3 and < 4 ? 4 : 19, 4) });
        check("manners: a stutter of the game makes no queue", On(stutter) == null);
    }

    // ---- Trust ------------------------------------------------------------------------------------------------------

    static void Sure(Action<string, bool> check)
    {
        static List<TrustOut> Play(double seconds, Func<double, TrustView> see)
        {
            var c = new Trust();
            var r = new List<TrustOut>();
            for (double t = 0; t < seconds; t += 0.1) r.Add(c.Step(see(t) with { Now = t }));
            return r;
        }
        var good = new TrustView(0, 22f) { Off = 0.1f, Room = 2f, Sight = null, Steering = 0.1f, Sideways = 1f };
        var calm = Play(20, _ => good);
        check("trust: ordinary driving is full trust, with nothing to say", calm.All(o => o is { Confidence: > 0.95f, Why: "", TakeOver: null }));

        // A closed road 260 m ahead, coming closer at 80 km/h.
        var closed = Play(11, t => good with { BreakAt = (float)(260 - 22 * t), BreakWhat = "goes into a closed road" });
        int first = closed.FindIndex(o => o.TakeOver != null);
        check($"trust: asks early to take over for a closed road (\"{(first >= 0 ? closed[first].TakeOver : "")}\")", first >= 0 && closed[first].Seconds is > 5f and < 12f && closed[first].TakeOver!.Contains("closed road"));
        check("trust: and keeps asking until it is there", closed.Skip(first).All(o => o.TakeOver != null));
        check("trust: the number falls all the way there", closed[^1].Confidence < 0.3f);

        var lost = Play(40, t => good with { Route = t is < 5 or > 8 });
        check("trust: a lost route takes half of it", lost[70].Confidence < 0.55f && lost[70].Why.Contains("route"));
        check($"trust: it comes back slowly after that ({lost[100].Confidence:F2}, {lost[^1].Confidence:F2})", lost[100].Confidence < 0.8f && lost[^1].Confidence > 0.95f);
        check("trust: one odd tick without a route means nothing", Play(10, t => good with { Route = t is < 5 or > 5.15 }).All(o => o.Confidence > 0.95f));
        check("trust: no line at all: take over now", Play(6, t => good with { Line = t < 3, Route = t < 3 })[^1] is { Confidence: < 0.35f, TakeOver: not null, Seconds: 0f });

        var tight = Play(10, t => good with { Room = -0.2f, RoomAt = (float)(220 - 22 * t) });
        check("trust: something it does not fit through ahead is told in time", tight.Any(o => o.TakeOver?.Contains("does not fit") == true && o.Seconds > 3f));
        check("trust: the same far away is no worry yet", Play(3, _ => good with { Room = 0.1f, RoomAt = 400f }).All(o => o.TakeOver == null && o.Confidence > 0.9f));

        // Back and forth around the limit: the call may not flicker.
        var wobble = Play(30, t => good with { Contact = (int)(t * 2) % 2 == 0 ? 0.8f : 3f, Off = 1.8f, Heading = 0.12f });
        int changes = wobble.Zip(wobble.Skip(1)).Count(p => (p.First.TakeOver == null) != (p.Second.TakeOver == null));
        check($"trust: a shaky reading does not make the call flicker ({changes} changes in 30 s)", changes <= 3);
        check("trust: standing still it asks for nothing", Play(10, _ => good with { Speed = 0f, Line = false, Route = false }).All(o => o.TakeOver == null));
        check("trust: a sharp street corner is nothing special", Play(5, _ => good with { Speed = 9f, Sideways = 7f }).All(o => o.Confidence > 0.9f));
        check("trust: the same force at 100 km/h is", Play(5, _ => good with { Speed = 28f, Sideways = 7.5f })[^1].Confidence < 0.6f);
    }

    // ---- GreenWave --------------------------------------------------------------------------------------------------

    // Green 15 s, amber 2 s, red 21 s, as recorded. Shift: how far into that it starts.
    static (LightPhase Phase, float Left) Lamp(double t, float shift) => (float)((t + shift) % 38) is var x && x < 15 ? (LightPhase.Green, 15 - x) : x < 17 ? (LightPhase.AmberToRed, 17 - x) : (LightPhase.Red, 38 - x);

    /// Drives up to a light; stops for red by itself at 1.6 m/s², as ETS2LA does.
    static (bool Stopped, bool RanRed, int Turns, float Most, List<WaveOut> Said) Approach(float distance, float set, float shift, bool wave, int queue = 0)
    {
        var w = new GreenWave();
        var said = new List<WaveOut>();
        float d = distance, v = set, most = 0, last = set;
        int turns = 0, way = 0;
        bool stopped = false, red = false;
        for (double t = 0; t < 90 && d > 0; t += 0.05)
        {
            var (phase, left) = Lamp(t, shift);
            float want = set;
            if (wave)
            {
                var o = w.Step(t, v, set, new LightAhead(7, phase, left, d, queue));
                said.Add(o);
                want = MathF.Min(set, o.Speed ?? set);
                most = MathF.Max(most, o.Speed ?? 0);
                if (MathF.Abs(want - last) > 0.4f) { int k = MathF.Sign(want - last); if (way != 0 && k != way) turns++; way = k; last = want; }
            }
            bool stop = phase == LightPhase.Red || phase == LightPhase.AmberToRed && v * v / 6 < d;
            float limit = stop ? MathF.Sqrt(3.2f * MathF.Max(d - 1.5f, 0)) : 99;
            float a = v > limit ? -MathF.Min(6, 1.4f + (v - limit) * 3) : v > want + 0.2f ? -0.9f : v < MathF.Min(want, limit) - 0.2f ? 1f : 0;
            v = MathF.Max(0, v + a * 0.05f);
            if (d < 2.5f && phase != LightPhase.Green && v < 0.7f) v = 0;
            stopped |= v < 0.5f;
            if (d - v * 0.05f <= 0 && phase == LightPhase.Red) red = true;
            d -= v * 0.05f;
        }
        return (stopped, red, turns, most, said);
    }

    static void Lights(Action<string, bool> check)
    {
        const float set = 50 / 3.6f;
        check("green: the phases carry the game's own numbers", (int)LightPhase.Green == 8 && (int)LightPhase.Red == 2 && (int)LightPhase.AmberToRed == 1 && (int)LightPhase.AmberToGreen == 4);
        // Red for another 20.5 s, 225 m away: at 50 km/h it has to stop.
        check("green: without it this one is a full stop", Approach(225, set, 17.5f, false).Stopped);
        var eased = Approach(225, set, 17.5f, true);
        check($"green: with it the truck rolls through ({eased.Said[0].Speed * 3.6f:F0} km/h: {eased.Said[0].Reason})", !eased.Stopped && !eased.RanRed && eased.Said[0].Speed < set);
        check("green: it never asks for less than 60 % while aiming, nor for more than the set speed", eased.Said.Where(o => !o.LiftOff && o.Speed != null).All(o => o.Speed >= 0.6f * set - 0.01f) && eased.Most <= set);

        int before = 0, after = 0, turns = 0, ran = 0;
        for (float s = 0; s < 38; s += 0.5f) { if (Approach(220, set, s, false).Stopped) before++; var a = Approach(220, set, s, true); if (a.Stopped) after++; if (a.RanRed) ran++; turns = Math.Max(turns, a.Turns); }
        check($"green: over all moments of the cycle fewer full stops ({before} to {after} of 76)", after < before - 3);
        check($"green: never over red, and it changes its mind once at most ({turns})", ran == 0 && turns <= 1);

        var green = Approach(150, set, 1, true);
        check("green: a green that lasts is left alone", green.Said.All(o => o.Speed == null));
        var ending = new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.Green, 3f, 160f));
        ending = ending.LiftOff ? ending : new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.Green, 1f, 110f));
        check($"green: foot off when the green will be gone ({ending.Reason})", ending is { LiftOff: true, Speed: not null } && ending.Reason.Contains("ends"));
        check("green: too close to stop for a changing light, it says nothing", new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.AmberToRed, 1.8f, 20f)).Speed == null);
        check("green: a queue at the line is given time to leave", new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.Red, 12f, 230f, 3)).Speed < (new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.Red, 12f, 230f)).Speed ?? set));
        check("green: a light that is off or flashing is no light", new GreenWave().Step(0, set, set, new LightAhead(1, LightPhase.Sleep, 5f, 100f)).Speed == null);

        var w = new GreenWave();
        for (double t = 0; t < 60; t += 0.1) { float x = (float)(t % 45); var (p, left) = x < 20 ? (LightPhase.Green, 20 - x) : x < 23 ? (LightPhase.AmberToRed, 23 - x) : (LightPhase.Red, 45 - x); w.Watch(t, 3, p, left); }
        check($"green: learns other phase lengths by watching ({w.Lasts(LightPhase.Green):F0}, {w.Lasts(LightPhase.AmberToRed):F0}, {w.Lasts(LightPhase.Red):F0} s)", MathF.Abs(w.Lasts(LightPhase.Green) - 20) < 0.3f && MathF.Abs(w.Lasts(LightPhase.Red) - 22) < 0.3f);
    }
}
