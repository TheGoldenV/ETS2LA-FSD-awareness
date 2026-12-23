using System.Numerics;

namespace BlindSpotBeeper;

/// <summary>What the exit coach tells the other features and the window.</summary>
public static class ExitCoach
{
    /// <summary>The way on needs the lane you are in, or one further over, soon: no overtaking now.</summary>
    public static volatile bool Near;

    /// <summary>
    ///  Side of a lane it still has to get you into and is asking for now, 0 none. Turn signals wait for it: one put on early
    ///  for the exit tells Pathfinding it is no lane change, and then the lane is never made.
    /// </summary>
    public static volatile int Wants;

    /// <summary>One line for the window, "" when there is nothing to say.</summary>
    public static volatile string Line = "";

    /// <summary>Very gentle brake it would like, 0 none. Cross traffic has the pedals.</summary>
    public static volatile float Ease;
}

/// <summary>
///  A stretch of road up to the next junction on your way. Lanes are counted from the right: 0 is the rightmost one going
///  your way.
/// </summary>
/// <param name="Length">Metres of it still ahead of you.</param>
/// <param name="Junction">Which junction it ends at.</param>
/// <param name="Through">
///  Which lane of this stretch leads into which lane of the next one, through that junction and along the route. Empty when
///  that is not known: nothing beyond it is judged.
/// </param>
public sealed record Leg(float Length, int Lanes, ulong Junction, IReadOnlyList<(int From, int To)> Through);

/// <summary>Lanes to cross for the way on.</summary>
/// <param name="Side">-1 left, 1 right.</param>
/// <param name="Lanes">To cross on the road you are on.</param>
/// <param name="Total">The same, with those to cross on the roads after it, up to that junction.</param>
/// <param name="Room">
///  Metres of road left to do it on. Junctions in between do not count (no changing lanes in those), nor does a road after
///  them that is too short for it: 22 Dec 00:21:56, the change was planned on 15 m of road between two junctions.
/// </param>
/// <param name="Junction">The first junction your lane does not go the right way at.</param>
public sealed record Need(int Side, int Lanes, int Total, float Room, ulong Junction);

/// <summary>Which lane the way on needs, and from how far out to start for it.</summary>
public static class ExitMath
{
    private const float Never = 1e6f;

    /// <summary>
    ///  Metres of road to start this many lane changes in: about 11 s a lane and a reserve of 4 s, more on fast roads, where
    ///  a gap may take a while to come.
    /// </summary>
    public static float Lead(int lanes, float speed) =>
        lanes <= 0 ? 0f : lanes * MathF.Max(speed * 11f, speed > 70f / 3.6f ? 250f : 80f) + MathF.Max(speed * 4f, 40f);

    /// <summary>The change your lane needs, or null when it goes the right way at every junction known.</summary>
    /// <param name="legs">The road you are on first.</param>
    /// <param name="lane">Yours, on the first of them.</param>
    public static Need? Next(IReadOnlyList<Leg> legs, int lane, float speed)
    {
        if (legs.Count == 0 || lane < 0 || lane >= legs[0].Lanes) return null;
        if (Until(legs, lane) is not { } wrong) return null;
        int first = 0;
        while (legs[first].Junction != wrong.Junction) first++;
        // What the next junctions need as well, as long as there is too little road before them to do it on.
        int last = first;
        while (last + 1 < legs.Count && legs[last + 1].Through.Count > 0 && legs[last + 1].Length < Lead(1, speed)) last++;
        for (; last >= first; last--)
            if (Next(legs, lane, speed, last, wrong) is { } need) return need;
        return null;
    }

    private static Need? Next(IReadOnlyList<Leg> legs, int lane, float speed, int last, (float Room, ulong Junction) wrong)
    {
        // From the back: what crossing lanes still costs from there on, for each lane on leaving a stretch and on entering it.
        float each = MathF.Max(Lead(1, speed) * 0.5f, 60f);
        var leaving = new (float Cost, int Count)[last + 1][];
        var entering = new (float Cost, int Count)[last + 1][];
        for (int k = last; k >= 0; k--)
        {
            leaving[k] = new (float, int)[legs[k].Lanes];
            entering[k] = new (float, int)[legs[k].Lanes];
            for (int l = 0; l < legs[k].Lanes; l++)
                leaving[k][l] = legs[k].Through.Where(t => t.From == l && (k == last || t.To < legs[k + 1].Lanes))
                    .Select(t => k == last ? (0f, 0) : entering[k + 1][t.To]).DefaultIfEmpty((Never, 0)).MinBy(c => c.Item1);
            for (int l = 0; l < legs[k].Lanes; l++)
                entering[k][l] = Enumerable.Range(0, legs[k].Lanes).Select(t => (Cost(Math.Abs(t - l), legs[k].Length, each) + leaving[k][t].Cost, Math.Abs(t - l) + leaving[k][t].Count))
                    .MinBy(c => c.Item1);
        }

        // The nearest of the lanes that leave the least crossing for later.
        float best = leaving[0].Min(c => c.Cost);
        if (best >= Never || leaving[0][lane].Cost <= best + 0.5f) return null;
        int to = Enumerable.Range(0, legs[0].Lanes).Where(l => leaving[0][l].Cost <= best + 0.5f).MinBy(l => Math.Abs(l - lane));
        int now = Math.Abs(to - lane), total = now + leaving[0][to].Count;

        // Up to which road it can wait: until doing it there costs more than doing it here.
        float room = legs[0].Length, sum = room;
        var here = new HashSet<int> { lane };
        for (int k = 1; k <= last; k++)
        {
            here = legs[k - 1].Through.Where(t => here.Contains(t.From) && t.To < legs[k].Lanes).Select(t => t.To).ToHashSet();
            sum += legs[k].Length;
            if (here.Count > 0 && here.Min(l => entering[k][l].Cost) <= now + best + 0.5f) room = sum;
        }
        return new Need(to < lane ? 1 : -1, now, total, room, wrong.Junction);
    }

    /// <summary>
    ///  Metres of road until this lane stops going the right way, and at which junction. Null when it goes on as far as is
    ///  known.
    /// </summary>
    public static (float Room, ulong Junction)? Until(IReadOnlyList<Leg> legs, int lane)
    {
        var here = new HashSet<int> { lane };
        float room = 0f;
        foreach (var leg in legs)
        {
            room += leg.Length;
            if (leg.Through.Count == 0) return null;
            here = leg.Through.Where(t => here.Contains(t.From)).Select(t => t.To).ToHashSet();
            if (here.Count == 0) return (room, leg.Junction);
        }
        return null;
    }

    /// <summary>
    ///  Whether going out to pass now would leave you in the wrong lane for the way on, with too little road to come back:
    ///  the lane to your left does not go the right way at a junction near enough.
    /// </summary>
    public static bool NoPassing(IReadOnlyList<Leg> legs, int lane, float speed) =>
        legs.Count > 0 && Next(legs, Math.Min(lane + 1, legs[0].Lanes - 1), speed) is { } back && back.Side == 1
        && back.Room < Lead(back.Total + 1, speed) + 300f;

    // Each lane crossed counts one, more where the road is too short for it.
    private static float Cost(int lanes, float length, float each) =>
        lanes == 0 ? 0f : lanes * (1f + 3f * MathF.Max(0f, MathF.Min(lanes * each / MathF.Max(length, 1f) - 1f, 6f)));
}

/// <summary>What the coach sees this tick.</summary>
/// <param name="Allowed">Assists on, on a road, lanes known.</param>
/// <param name="Busy">Another feature is moving you, or holding a change.</param>
/// <param name="Off">Metres right of the middle of your lane.</param>
/// <param name="Blinker">-1 left, 1 right, 0 off.</param>
/// <param name="Given">Side of a signal you gave yourself this moment.</param>
/// <param name="Yours">The last time the indicator went off, no program had pressed it.</param>
/// <param name="YouSteer">Side you are steering to yourself, for a while already.</param>
/// <param name="Planned">Side of a lane change Pathfinding already has for this road.</param>
/// <param name="Taken">The lane on that side is not free.</param>
/// <param name="Flow">Speed of the traffic in that lane, 0 if there is none.</param>
/// <param name="Easing">The merge helper is already changing the speed.</param>
public readonly record struct CoachView(
    double Now, bool Allowed, bool Busy, Need? Need, float Speed, float Off, int Blinker, int Given, bool Yours, int YouSteer,
    int Planned, bool Taken, float Flow, bool Easing);

/// <param name="Press">Side to press the indicator to, 0 not at all.</param>
/// <param name="Brake">0 to 1, very gentle.</param>
/// <param name="TooLate">It cannot be done any more: let the route go on from the lane you are in. Once per junction.</param>
/// <param name="Note">For the log, when something changes.</param>
public readonly record struct CoachStep(int Press, float Brake, bool TooLate, string Status, string? Note);

/// <summary>
///  Gets you into the lane your route needs, early and one lane at a time, by pressing the indicator. When a change is held
///  up, dropped, or you end up back where you were, it asks again after a pause that gets shorter. You always win: signal or steer
///  the other way, or switch its signal off twice, and it leaves you alone until that junction is behind you.
/// </summary>
public sealed class ExitAsk
{
    private const double Waits = 2.0;       // s for a press to show on the dashboard
    private const double Useless = 5;       // s with the indicator on and nothing planned: nobody took it as an order
    private const float Slower = 15f / 3.6f, Slowest = 50f / 3.6f;

    private ulong junction;                 // the one all this is about
    private int lanes, tries, refusals, outs;
    private bool alone, late, hinted, slowing, spoke;
    private int asked;                      // side our signal is on for, 0 if it is not ours
    private double askedAt = -100, next = -100, seenOn = -100, goneAt = -100, yoursAt = -100;

    /// <summary>How many times it has asked for the lane it wants now.</summary>
    public int Tries => tries;
    public bool Alone => alone;
    /// <summary>Side our own signal is on for, 0 if none.</summary>
    public int Asked => asked;
    public void Drop() => asked = 0;

    public CoachStep Step(CoachView v)
    {
        if (!v.Allowed) { slowing = false; return new(0, 0f, false, "", null); }
        double now = v.Now;
        if (v.Given != 0 || v.YouSteer != 0) yoursAt = now;
        if (v.Need is not { } n)
        {
            // Needs come and go for a moment where the map is read anew.
            if (goneAt < 0) goneAt = now;
            string? done = null;
            int off = 0;
            if (junction != 0 && now - goneAt > 1.5)
            {
                if (tries > 0 && !late && !alone) done = "in the lane your route needs";
                // Pathfinding switches off what it changed lanes for; what is left over is ours to switch off.
                if (asked != 0 && v.Blinker == asked && v.Planned == 0 && !v.Busy && now - askedAt > 5) off = asked;
                Forget();
            }
            return new(off, 0f, false, "", done);
        }
        goneAt = -1;
        if (n.Junction != junction)
        {
            // The signal may still be on from the last one, and it stays ours.
            var (had, at) = (asked, askedAt);
            Forget();
            if (had != 0 && v.Blinker == had) (asked, askedAt) = (had, at);
            (junction, lanes) = (n.Junction, n.Total);
        }
        if (asked == -n.Side && v.Blinker == asked && v.Planned == 0 && !v.Busy && now - askedAt > 5)
        {
            int wrong = asked;
            asked = 0;
            return new(wrong, 0f, false, "", "that signal is not needed any more");
        }

        string way = n.Side < 0 ? "left" : "right", over = n.Lanes == 1 ? "one lane" : $"{n.Lanes} lanes";
        string goal = $"route needs {over} to the {way} in {n.Room:F0} m{(n.Total > n.Lanes ? $", {n.Total} in all" : "")}";
        if (late) return new(0, 0f, false, $"TOO LATE for the {way} lane, staying in this one", null);

        // You decide otherwise. Moving out by yourself before it asked for anything is no answer to it: it then waits a little.
        if (!alone && spoke && (v.Given == -n.Side || v.YouSteer == -n.Side)) return Leave(v, goal, v.Given == -n.Side ? "you signalled the other way" : "you steered the other way");
        if (alone) return new(0, 0f, false, $"LEFT TO YOU: {goal}", null);

        // A lane nearer: start afresh for the next one. A lane further out: ask again soon.
        string? note = null;
        if (n.Total < lanes) { note = $"one lane nearer, {n.Total} to go"; tries = 0; next = now + 2; }
        else if (n.Total > lanes)
        {
            // Each time back out right after getting in: the plan and the map do not agree here. Not a game to play for ever.
            if (++outs > 3) return Leave(v, goal, "moved out of that lane again and again");
            note = $"a lane further out again, {n.Total} to go";
            next = Math.Max(next, now + 2);
        }
        lanes = n.Total;

        if (v.Blinker == n.Side) seenOn = now;
        // A change that is held up is not under way.
        bool moving = v.Planned == n.Side && v.Blinker == n.Side && !v.Busy || v.Off * n.Side > 1.1f;

        // The room is that for the lanes to cross here. Those on the roads after it have their own.
        if (!moving && (ChangeMath.TooLate(n.Room, v.Speed, Geometry.LaneMetres * n.Lanes) || n.Room < 12f))
        {
            late = true;
            slowing = false;
            int leftOn = asked != 0 && v.Blinker == asked && v.Planned == 0 && !v.Busy ? asked : 0;
            asked = 0;
            return new(leftOn, 0f, true, $"TOO LATE for the {way} lane, staying in this one", $"too late for {over} to the {way}, {n.Room:F0} m left at {v.Speed * 3.6f:F0} km/h: staying in this lane");
        }

        // The signal is off and the lane is not made.
        if (asked != 0 && v.Blinker != asked && now - askedAt > Waits && now - seenOn < 0.5 + Waits)
        {
            bool you = v.Yours && !v.Busy;
            asked = 0;
            next = Math.Max(next, now + Pause());
            if (you && ++refusals >= 2) return Leave(v, goal, "you switched the signal off twice");
            note = you ? "you switched the signal off, asking once more" : $"the change did not happen, asking again in {Pause():F0} s";
        }

        float lead = ExitMath.Lead(n.Total, v.Speed);
        // A lane with somebody in it takes longer to get into.
        if (n.Room > lead * (v.Taken ? 1.6f : 1f) && asked == 0)
        {
            slowing = false;
            if (n.Room > lead * 2f) return new(0, 0f, false, "", note);
            if (!hinted) { hinted = true; note ??= goal; }
            return new(0, 0f, false, $"SOON: {goal}", note);
        }

        int urgency = tries >= 4 || n.Room < lead * 0.4f ? 2 : tries >= 2 || n.Room < lead * 0.7f ? 1 : 0;
        string head = urgency == 2 ? "NOW" : urgency == 1 ? "INSISTING" : "MOVING OVER";
        float brake = Ease(v, urgency);
        if (moving || v.Blinker == n.Side)
        {
            // On, but nobody took it as an order: off and on again.
            if (asked != 0 && !moving && !v.Busy && !v.Taken && v.Planned == 0 && now - askedAt > Useless)
            {
                asked = 0;
                next = now + 1.5;
                return new(n.Side, 0f, false, $"{head}: {goal}", "the signal did nothing, pressing it again");
            }
            return new(0, brake, false, $"{head}: {goal}{(v.Taken ? ", lane not free yet" : "")}", note);
        }

        string wait = v.Busy ? ", waiting: busy" : v.Blinker != 0 ? ", waiting: the other signal is on" : "";
        bool ready = !v.Busy && now - yoursAt > (urgency == 2 ? 1.5 : 5) && v.Blinker == 0 && v.Planned == 0 && now >= next && now - askedAt > Waits && v.Speed > 3f && MathF.Abs(v.Off) < 1.1f;
        if (!ready) return new(0, brake, false, $"{head}: {goal}{wait}", note);

        tries++;
        spoke = true;
        (asked, askedAt) = (n.Side, now);
        return new(n.Side, brake, false, $"{head}: {goal}", $"asking for a lane to the {way}{(tries > 1 ? $", {tries} times now" : "")}: {goal}");
    }

    // Shorter each time, down to a second and a half.
    private double Pause() => tries >= 4 ? 1.5 : tries >= 2 ? 2.5 : 4;

    // A little slower than the lane you want into, so that a gap comes past. Only when it presses, never below 50 km/h.
    private float Ease(CoachView v, int urgency)
    {
        bool want = urgency > 0 && v.Taken && !v.Easing && v.Flow > 0f && v.Planned != -v.Need!.Side;
        float floor = MathF.Max(MathF.Max(v.Flow - (urgency == 2 ? Slower : Slower * 0.5f), Slowest), 0f);
        // Down to it, then let go until it is clearly above again: no pumping.
        slowing = want && (slowing ? v.Speed > floor + 0.3f : v.Speed > floor + 1.5f);
        return slowing ? Math.Clamp(0.02f + (v.Speed - floor) * 0.01f, 0.02f, 0.07f) : 0f;
    }

    private CoachStep Leave(CoachView v, string goal, string why)
    {
        int leftOn = asked != 0 && v.Blinker == asked && v.Planned == 0 && !v.Busy ? asked : 0;     // our signal, and nobody took it up yet
        alone = true;
        slowing = false;
        asked = 0;
        return new(leftOn, 0f, false, $"LEFT TO YOU: {goal}", $"{why}, leaving the lane to you until after the junction");
    }

    private void Forget()
    {
        junction = 0;
        lanes = tries = refusals = outs = asked = 0;
        alone = late = hinted = slowing = spoke = false;
        next = askedAt = seenOn = -100;
    }
}

/// <summary>One way through a junction.</summary>
/// <param name="CarsOnly">Some of it is a lane trucks may not take.</param>
/// <param name="Turn">Radians it turns.</param>
public readonly record struct WayThrough(Vector3 Start, Vector3 End, bool CarsOnly, float Turn);

/// <summary>Which way through a junction fits the lane before it. For repairs to Pathfinding's plan.</summary>
public static class SeamMath
{
    /// <summary>
    ///  The way that starts where you come from, -1 if none does. One for cars only is taken only if there is no other. Then
    ///  the one that ends where the route goes on (if given), else the straightest.
    /// </summary>
    public static int Pick(IReadOnlyList<WayThrough> ways, Vector3 from, float within, Vector3? onto = null) =>
        Enumerable.Range(0, ways.Count).Where(i => Flat(ways[i].Start, from) <= within)
            .OrderBy(i => ways[i].CarsOnly).ThenBy(i => onto is { } o ? MathF.Round(Flat(ways[i].End, o)) : 0f).ThenBy(i => MathF.Abs(ways[i].Turn))
            .DefaultIfEmpty(-1).First();

    /// <summary>
    ///  The way for trucks to take in place of one for cars only, -1 to leave it. From another lane only with the road to
    ///  change over: 150 m, and six seconds a lane.
    /// </summary>
    /// <param name="distance">Metres to the junction.</param>
    public static int InsteadOfCars(IReadOnlyList<WayThrough> ways, int now, float distance, float speed)
    {
        if (now < 0 || !ways[now].CarsOnly) return -1;
        int best = Enumerable.Range(0, ways.Count).Where(i => !ways[i].CarsOnly).OrderBy(i => Flat(ways[i].Start, ways[now].Start)).DefaultIfEmpty(-1).First();
        if (best < 0) return -1;
        float aside = Flat(ways[best].Start, ways[now].Start);
        if (aside < 1f) return distance > 0f ? best : -1;
        float lanes = MathF.Max(1f, MathF.Round(aside / Geometry.LaneMetres));
        return distance >= MathF.Max(150f, lanes * 6f * speed) ? best : -1;
    }

    /// <summary>The truck stands on this point of a path and faces along it: within 2 m and 20 degrees.</summary>
    public static bool OnIt(Vector3 truck, Vector3 forward, Vector3 point, Vector3 along)
    {
        var (a, b) = (new Vector2(forward.X, forward.Z), new Vector2(along.X, along.Z));
        return Flat(truck, point) <= 2f && MathF.Abs(truck.Y - point.Y) < 3f
               && Vector2.Dot(a, b) >= MathF.Cos(MathF.PI / 9f) * MathF.Max(a.Length() * b.Length(), 1e-6f);
    }

    /// <summary>Metres the point lies right of the line through a and b, seen going from a to b.</summary>
    public static float Aside(Vector3 a, Vector3 b, Vector3 point)
    {
        var along = new Vector2(b.X - a.X, b.Z - a.Z);
        return along.Length() < 0.01f ? 0f : ((point.Z - a.Z) * along.X - (point.X - a.X) * along.Y) / along.Length();
    }

    public static float Flat(Vector3 a, Vector3 b) => new Vector2(a.X - b.X, a.Z - b.Z).Length();
}
