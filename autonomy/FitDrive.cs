using CrossTraffic;

namespace Autonomy;

/// <param name="Allowed">Assists on, switch on, the scene covers the way ahead, nobody stronger at the wheel.</param>
/// <param name="YouAct">You hold the wheel, or your foot is down.</param>
/// <param name="Age">Seconds since the plan was made.</param>
/// <param name="Wanted">How sharply to turn to follow the plan: TightPlan.Steer.</param>
/// <param name="Gain">Curvature per unit of steering, negative.</param>
/// <param name="Wheel">Where the game's wheel is now.</param>
/// <param name="RigLength">Metres, trailer included.</param>
public readonly record struct FitView(double Now, bool Allowed, bool YouAct, float Speed, FitPlan? Fit, double Age, float Wanted, float Gain, float Wheel, float RigLength);

/// <param name="Steer">What to send, null: nothing.</param>
/// <param name="Cap">No faster than this (m/s), null: no wish. 0: stand.</param>
/// <param name="Let">Just let go: put the wheel back.</param>
/// <param name="StopIn">Metres left to something that is in the way, and the speed to be down to there: 0 to stand.</param>
public readonly record struct FitOut(float? Steer, float? Cap, bool Let, string Panel, string? Note, float? StopIn = null, float End = 0f);

/// <param name="Plan">The way with comfortable room.</param>
/// <param name="Needed">Along the route itself something would be touched, or nearly.</param>
/// <param name="Veto">The way around would go through a railing, or further aside than it may.</param>
public sealed record FitPlan(TightPlan Plan, bool Needed, bool Veto);

/// <summary>
///  Judges a plan before anybody steers by it. The scan is good at what is there, not at what is not: a gate or a parked trailer
///  can be missing. So it only leaves the route where the route itself hits something, and not far.
/// </summary>
public sealed class FitJudge
{
    /// <summary>Air (m) with which the route is left alone, however tight it looks. On the open road only a touch counts.</summary>
    public const float Enough = 0.1f;
    /// <summary>Furthest aside, m.</summary>
    public const float Aside = 2.2f;
    private const float RailError = 0.35f;     // m the railings may be too close

    private readonly TightFit comfortable = new(), bare = new();
    private TightPlan? last;

    public void Reset() => last = null;

    /// <param name="input">Its field without the railings.</param>
    public FitPlan Plan(TightInput input, ObstacleField rails)
    {
        var plan = comfortable.Plan(input with { Previous = last });
        last = plan;
        if (plan.Verdict == TightVerdict.Clear) return new(plan, false, false);
        bool needed = plan.Verdict == TightVerdict.Blocked || bare.Plan(input with { Margin = input.Speed > 55f / 3.6f ? 0f : Enough, Previous = null }).Verdict != TightVerdict.Clear;
        return new(plan, needed, needed && plan.Verdict != TightVerdict.Blocked && Bad(plan, rails, input.Top));
    }

    internal static bool Bad(TightPlan plan, ObstacleField rails, float top)
    {
        for (int i = 0; i + 1 < plan.Path.Length && i < plan.Offset.Length && i < plan.Swept.Length; i++)
        {
            if (MathF.Abs(plan.Offset[i]) > Aside + 0.8f) return true;      // so far off already that this is not the route to follow
            if (MathF.Abs(plan.Offset[i]) < 0.1f || rails.Count == 0) continue;
            var (l, r) = plan.Swept[i];
            System.Numerics.Vector2 a = new(l.X, l.Z), b = new(r.X, r.Z), way = new(plan.Path[i + 1].X - plan.Path[i].X, plan.Path[i + 1].Z - plan.Path[i].Z);
            float half = System.Numerics.Vector2.Distance(a, b) / 2f - RailError, step = way.Length();
            if (half < 0.2f || step < 1e-3f) continue;
            if (rails.Hits(new Box((a + b) / 2f, way / step, MathF.Max(step, 0.5f) / 2f, half), plan.Path[i].Y, 0f, top)) return true;
        }
        return false;
    }
}

/// <summary>
///  When the tight fit planner gets the wheel. Only where the route itself would touch something or come too close: takes
///  over a few seconds before the place where its line leaves the route's, and hands back when the whole rig is past.
/// </summary>
public sealed class FitDrive
{
    public const float Fastest = 50f / 3.6f;
    private const float Creep = 5f / 3.6f, Crawl = 12f / 3.6f;     // slowest it makes you go where it does fit
    private const float Worth = 0.15f;           // m aside that are worth steering for
    private const float Slowdown = 1.2f;         // m/s²

    /// <summary>
    ///  The route from a little behind the truck on. A line that starts far behind it leaves the planner looking at road already
    ///  driven. Of a line that comes by twice it takes the first pass that points the truck's way.
    /// </summary>
    public static System.Numerics.Vector3[] FromHere(IReadOnlyList<System.Numerics.Vector3> line, System.Numerics.Vector2 nose, System.Numerics.Vector2 forward, float behind = 10f)
    {
        int at = -1;
        float best = float.MaxValue;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            var way = new System.Numerics.Vector2(line[i + 1].X - line[i].X, line[i + 1].Z - line[i].Z);
            if (System.Numerics.Vector2.Dot(way, forward) <= 0f) continue;
            float d = System.Numerics.Vector2.Distance(new(line[i].X, line[i].Z), nose) + i * 0.02f;
            if (d < best) (best, at) = (d, i);
        }
        if (at < 0) return line.ToArray();
        for (float back = 0f; at > 0 && back < behind; at--) back += System.Numerics.Vector3.Distance(line[at], line[at - 1]);
        return line.Skip(at).ToArray();
    }
    public bool On { get; private set; }

    /// <summary>Seconds it has been standing before something that does not let it through.</summary>
    public double Stood(double now) => blockedSince >= 0 && standSince >= 0 && (deep || now - standSince > 8) ? now - standSince : 0;

    private double last = -100, restUntil = -100, nothingSince = -1, blockedSince = -1, standSince = -1;
    private float steer;
    private FitPlan? judged;
    private int blockedRun, deepRun, clearRun;   // plans in a row that say so
    private bool deep;
    private readonly Dictionary<string, double> told = new();

    public void Reset() { On = deep = false; blockedRun = deepRun = clearRun = 0; judged = null; nothingSince = blockedSince = standSince = -1; told.Clear(); }

    private FitOut held;
    private double goodAt = -100;

    /// <param name="v">Without a plan, or with an old one, it goes on as it was for a second: letting go beside a pole is worse.</param>
    public FitOut Step(in FitView v)
    {
        bool fresh = v.Fit is { Plan.Path.Length: > 1 } && v.Age <= 0.8, may = v.Allowed && !v.YouAct && v.Now >= restUntil;
        if (!fresh && may && v.Now - goodAt < 1 && (On || held.StopIn != null))
        {
            float gone = v.Speed * (float)Math.Clamp(v.Now - last, 0, 0.2);
            last = v.Now;
            return held = held with { StopIn = held.StopIn is { } left ? MathF.Max(left - gone, 0f) : null };
        }
        var o = Judge(v);
        (held, goodAt) = fresh && may ? (o with { Let = false, Note = null }, v.Now) : (new FitOut(null, null, false, "", null), -100);
        return o;
    }

    private FitOut Judge(in FitView v)
    {
        float dt = (float)Math.Clamp(v.Now - last, 0.01, 0.2);
        last = v.Now;
        bool let = false;
        FitOut Leave(string? note) { let = On; On = false; nothingSince = -1; return new(null, null, let, "", let ? note : null); }

        if (v.YouAct) { restUntil = v.Now + 4; blockedSince = -1; blockedRun = deepRun = 0; deep = false; return Leave("Tight fit: you steer"); }
        if (!v.Allowed || v.Fit is not { Plan: { Path.Length: > 1 } plan } fit || v.Age > 0.8 || v.Now < restUntil) { blockedSince = standSince = -1; blockedRun = deepRun = 0; deep = false; return Leave("Tight fit: off again"); }

        // Where its line leaves the route's, and whether a tight place is ahead or still beside the rig.
        float first = float.MaxValue;
        for (int i = 0; i < plan.Along.Length; i++)
            if (MathF.Abs(plan.Offset[i]) > Worth) { first = plan.Along[i]; break; }
        bool beside = plan.Pinch is { } p && p.Ahead < 12f && p.Ahead > -v.RigLength && MathF.Min(p.Left, p.Right) < 1f;
        bool changed = plan.Verdict is TightVerdict.Shifted or TightVerdict.Tight && (fit.Needed || On) && !fit.Veto;
        bool blocked = plan.Verdict == TightVerdict.Blocked, yours = fit.Needed && fit.Veto;

        // One reading is not a wall, however close it looks: three plans in a row have to say so, and three to take it back.
        if (!ReferenceEquals(fit, judged))
        {
            judged = fit;
            blockedRun = blocked ? blockedRun + 1 : 0;
            bool over = blocked && Overlap(plan) > (deep ? 0.2f : 0.3f);
            (deepRun, clearRun) = over ? (deepRun + 1, 0) : (0, clearRun + 1);
            if (deepRun >= Sure) deep = true;
            else if (clearRun >= Sure) deep = false;
        }

        // ---- speed ----
        float? cap = null, stopIn = null;
        float end = 0f;
        string panel = "";
        if (changed || blocked || yours)
        {
            float slow = float.MaxValue;
            for (int i = 0; i < plan.Along.Length && i < plan.Speeds.Length; i++)
                if (plan.Speeds[i] < TightPlan.NoCap && plan.Along[i] >= 0f)
                {
                    float at = MathF.Max(plan.Speeds[i], Crawl);
                    slow = MathF.Min(slow, MathF.Sqrt(at * at + 2f * Slowdown * plan.Along[i]));
                }
            if (plan.StopAhead is { } stop)
            {
                // Ten of 614 real lanes that trucks do take look a little too narrow in the map: past those it creeps. It only
                // stands for what is well in the way.
                float slowest = deep ? 0f : Creep;
                // Firmly for a near miss only while that still helps: not beside it already, and not at speed on the open road.
                // At that speed something solid has to be there for twice as long as well.
                if (v.Speed < 16f ? deep || stop > 1.5f : deep && deepRun >= 2 * Sure) (stopIn, end) = (MathF.Max(stop, 0f), slowest);
                slow = MathF.Min(slow, MathF.Sqrt(slowest * slowest + 2f * Slowdown * MathF.Max(stop - 0.5f, 0f)));
            }
            // Around it would be too far aside, or through a railing: past it slowly, with you at the wheel.
            if (yours && first < float.MaxValue) slow = MathF.Min(slow, MathF.Sqrt(Crawl * Crawl + 2f * Slowdown * MathF.Max(first, 0f)));
            if (slow < 25f) cap = slow;
            if (yours) panel = $"STEER YOURSELF: {What(plan)}";
        }
        if (!blocked) blockedSince = standSince = -1;
        else
        {
            if (blockedSince < 0) blockedSince = v.Now;
            if (blockedRun < Sure) cap = stopIn = null;
            if (v.Speed > 0.3f) standSince = -1; else if (standSince < 0) standSince = v.Now;
            panel = !deep ? $"VERY TIGHT, creeping: {What(plan)}" : standSince >= 0 ? "DOES NOT FIT: steer, or press the throttle to go on" : $"DOES NOT FIT: {What(plan)}";
        }

        // ---- wheel ----
        if (On && yours) return Leave("Tight fit: over to you, no safe way around") with { Cap = cap, Panel = panel, StopIn = stopIn, End = end };
        bool worth = changed && (first < MathF.Max(15f, v.Speed * 3.5f) || beside);
        if (!On)
        {
            if (!worth || v.Speed > Fastest || v.Speed < -0.3f) return new(null, cap, false, panel, Tell(panel, v.Now), stopIn, end);
            On = true;
            steer = v.Wheel;
            nothingSince = -1;
        }
        else if (!worth && !blocked)
        {
            if (nothingSince < 0) nothingSince = v.Now;
            if (v.Now - nothingSince > 0.7) return Leave("Tight fit: past it, the route goes on");
        }
        else nothingSince = -1;

        float limit = LaneKeep.SteerLimit(v.Speed, v.Gain), rate = LaneKeep.RateAt(v.Speed) * dt;
        float want = Math.Clamp(v.Wanted / (MathF.Abs(v.Gain) > 0.02f ? v.Gain : -0.155f), -limit, limit);
        steer = Math.Clamp(want, steer - rate, steer + rate);
        if (panel == "") panel = $"STEERING PAST: {What(plan)}";
        return new(steer, cap, false, panel, Tell(panel, v.Now), stopIn, end);
    }

    private const int Sure = 3;
    private static float Overlap(TightPlan plan) => plan.Pinch is { } p ? -MathF.Min(p.Left, p.Right) : 1f;

    // Each kind of message once, and not again within ten seconds, however it goes to and fro between two of them.
    private string? Tell(string panel, double now)
    {
        if (panel == "") return null;
        string kind = panel[..Math.Min(panel.Length, 8)];
        bool fresh = !told.TryGetValue(kind, out double at) || now - at > 10;
        told[kind] = now;
        return fresh ? "Tight fit: " + panel.ToLowerInvariant() : null;
    }

    private static string What(TightPlan plan)
    {
        if (plan.Pinch is not { } p) return "tight spot";
        bool left = p.Left < p.Right;
        float air = MathF.Min(p.Left, p.Right);
        string who = p.Unit == 0 ? "truck" : "trailer", side = left ? "left" : "right";
        return air < 0f ? $"{who} would touch on the {side} in {MathF.Max(p.Ahead, 0f):F0} m" : $"{air * 100f:F0} cm for the {who} on the {side} in {MathF.Max(p.Ahead, 0f):F0} m";
    }
}

/// <summary>
///  Whether the scan can be believed here. A map mod can move a booth, or a file may say solid where nothing is: if the truck
///  is well inside something and simply drives on, that thing is not there. Then the scan has no say until it is far behind.
/// </summary>
public sealed class SceneTrust
{
    private const float Deep = 0.3f;       // m inside, so a wrong width or a kerb does not count
    private System.Numerics.Vector2? wrongAt;
    private int run;

    public bool Good { get; private set; } = true;

    /// <param name="hitNow">New damage in the last second: then it is there after all.</param>
    /// <returns>A line for the log when it changes its mind.</returns>
    public string? Step(ObstacleField field, Box truck, float y, float speed, bool hitNow)
    {
        if (wrongAt is { } at)
        {
            if (System.Numerics.Vector2.Distance(at, truck.Centre) < 250f) return null;
            (wrongAt, Good) = (null, true);
            return "Scan: believed again";
        }
        bool inside = speed > 1.5f && !hitNow && field.Hits(truck with { HalfWidth = truck.HalfWidth - Deep, HalfLength = truck.HalfLength - Deep }, y);
        run = inside ? run + 1 : 0;
        if (run < 4) return null;
        (wrongAt, Good, run) = (truck.Centre, false, 0);
        return "Scan: driving through something it calls solid, so it is wrong here: not used for the next 250 m";
    }
}
