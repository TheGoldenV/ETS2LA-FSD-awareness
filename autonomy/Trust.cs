namespace Autonomy;

/// <summary>
///  What is known about the way ahead just now. Leave out (null, or the value given here) whatever nobody measured: it then
///  says nothing, good or bad.
/// </summary>
public readonly record struct TrustView(double Now, float Speed)
{
    /// <summary>There is a line to follow, and it is the route's own (not a stand-in for a lost one).</summary>
    public bool Line { get; init; } = true;
    public bool Route { get; init; } = true;
    /// <summary>Metres the truck is off that line, and radians it points away from it.</summary>
    public float? Off { get; init; }
    public float Heading { get; init; }
    /// <summary>Metres of line left ahead of the bumper; null while a route goes on beyond its end.</summary>
    public float? LineLeft { get; init; }
    /// <summary>Metres to where the line does something no truck can: jumps sideways, runs into a closed road or a wall.</summary>
    public float? BreakAt { get; init; }
    /// <summary>What it does there, for the text: "jumps 4 m sideways", "goes into a closed road".</summary>
    public string BreakWhat { get; init; } = "ends in something odd";
    /// <summary>The scan of the solid things around is ready.</summary>
    public bool Scanned { get; init; } = true;
    /// <summary>Metres of air at the tightest spot ahead (the smaller side), and metres to it.</summary>
    public float? Room { get; init; }
    public float RoomAt { get; init; }
    /// <summary>Metres of its own way in sight, null when nothing limits it.</summary>
    public float? Sight { get; init; }
    /// <summary>The wheel, as a part of how far it can or may be turned (0 to 1).</summary>
    public float Steering { get; init; }
    /// <summary>Sideways m/s² the next few seconds of line ask for at this speed.</summary>
    public float Sideways { get; init; }
    /// <summary>Seconds until it would touch the nearest vehicle in its way if both carry on, null when there is none.</summary>
    public float? Contact { get; init; }
    /// <summary>In a junction, or close to one, that it cannot make out.</summary>
    public bool UnknownJunction { get; init; }

    public TrustView() : this(0, 0f) { }
}

/// <param name="Confidence">0 to 1.</param>
/// <param name="Why">What holds it down most, "" above 0.85.</param>
/// <param name="TakeOver">What to tell the driver ("in 9 s: take over, ..."), null when there is no need.</param>
/// <param name="Seconds">Seconds until then, 0 for now.</param>
public readonly record struct TrustOut(float Confidence, string Why, string? TakeOver, float Seconds);

/// <summary>
///  One number for how sure the truck is of what it does. Every doubt takes its part off, the biggest one is named. It falls
///  at once and comes back slowly, and the call to take over stays until things are clearly better, so neither flickers.
/// </summary>
public sealed class Trust
{
    /// <summary>Below this it asks you to take over, above the other it stops asking.</summary>
    public float Ask { get; init; } = 0.35f;
    public float Enough { get; init; } = 0.6f;

    private const double After = 20;        // seconds a lost route is held against it
    private double at = double.MinValue, lostAt = -1000, goneSince = -1, lowSince = -1, asking = -1000, betterSince = -1;
    private float value = 1f;
    private bool had, asked;
    private string why = "", told = "";
    private readonly Queue<double> losses = new();

    public TrustOut Step(in TrustView v)
    {
        double dt = at == double.MinValue ? 1.0 : Math.Clamp(v.Now - at, 0, 1);
        at = v.Now;
        // A gap of a tick or two while the route is planned again is not a loss.
        if (v.Route) { had = true; goneSince = -1; }
        else if (goneSince < 0) goneSince = v.Now;
        if (!v.Route && had && v.Now - goneSince > 0.4) { had = false; losses.Enqueue(v.Now); lostAt = v.Now; }
        while (losses.Count > 0 && v.Now - losses.Peek() > 90) losses.Dequeue();

        float speed = MathF.Max(v.Speed, 0f), all = 1f, worst = 1f;
        string worstWhy = "";
        float? when = null;
        string what = "";
        void Doubt(float part, string reason, float? seconds = null)
        {
            part = Math.Clamp(part, 0f, 1f);
            all *= part;
            if (part < worst) (worst, worstWhy) = (part, reason);
            if (seconds is { } s && part < 0.75f && s < 14f && (when == null || s < when)) (when, what) = (s, reason);
        }
        // Full trust above "good", the least below "bad", even in between.
        static float Between(float x, float bad, float good, float least) => least + (1f - least) * Math.Clamp((x - bad) / (good - bad), 0f, 1f);
        // Something ahead matters more the nearer it is in time; at walking pace a few metres are plenty.
        float Seconds(float metres) => MathF.Max(metres, 0f) / MathF.Max(speed, 2f);

        if (!v.Line) Doubt(0.15f, "no line to follow", 0f);
        else if (!v.Route && !had) Doubt(0.45f, "the route is gone, following the map lane");
        else if (v.Now - lostAt < After) Doubt(Between((float)(v.Now - lostAt), 0f, (float)After, 0.6f), "the route was lost a moment ago");
        if (losses.Count > 1) Doubt(0.8f - 0.1f * MathF.Min(losses.Count - 1, 3), $"the route was lost {losses.Count} times in a short while");

        if (v.Line && v.Off is { } off)
        {
            // Further off is normal while it turns or changes lanes slowly; at speed it is not.
            float free = speed > 14f ? 0.9f : 1.6f;
            Doubt(Between(-MathF.Abs(off), -free - 2.2f, -free, 0.4f), $"{MathF.Abs(off):F1} m beside its line");
            if (speed > 8f) Doubt(Between(-MathF.Abs(v.Heading) * speed, -5f, -1.8f, 0.4f), "pointing away from its line");
        }
        if (v.Line && v.LineLeft is { } left && speed > 3f) Doubt(Between(Seconds(left), 1.5f, 7f, 0.35f), "the line ends", Seconds(left));
        if (v.BreakAt is { } gap) Doubt(Between(Seconds(gap), 2f, 12f, 0.2f), "the line " + v.BreakWhat, Seconds(gap));
        if (!v.Scanned) Doubt(0.9f, "still scanning the surroundings");
        else if (v.Room is { } room)
        {
            float tight = Between(room, -0.1f, 0.6f, 0.2f), near = Math.Clamp(1f - Seconds(v.RoomAt) / 15f, 0f, 1f);
            Doubt(1f - (1f - tight) * near, room < 0f ? "it does not fit through ahead" : $"tight ahead, {room:F1} m of air", Seconds(v.RoomAt));
        }
        if (v.Sight is { } sight && speed > 5f)
        {
            float stop = speed * 0.5f + speed * speed / 9f;
            Doubt(Between(sight / MathF.Max(stop, 1f), 0.6f, 1.3f, 0.5f), $"only {sight:F0} m of the road in sight");
        }
        if (speed > 3f) Doubt(Between(-v.Steering, -1f, -0.7f, 0.5f), "the wheel is near its limit");
        // Street corners are taken at 6 to 8 m/s² every day (the cab swings round fast at 35 km/h); on the open road that is wild.
        if (speed > 14f) Doubt(Between(-v.Sideways, -8.5f, -4.8f, 0.3f), "too fast for this bend");
        // Nothing it could still brake or steer for in time. (The recordings hint the same, but hold only half a minute above
        // 160 km/h, with two mishaps in it.)
        Doubt(Between(-speed, -48f, -37f, 0.6f), "too fast for it to make up for anything");
        if (v.Contact is { } touch && speed > 2f) Doubt(Between(touch, 1f, 4f, 0.35f), "a vehicle is very close ahead");
        if (v.UnknownJunction) Doubt(0.7f, "a junction it does not know");

        // Down within half a second, up again over several.
        float rate = all < value ? 3f : 0.12f;
        value = all < value ? MathF.Max(all, value - rate * (float)dt) : MathF.Min(all, value + rate * (float)dt);
        // The doubt that brought it down is named until it is over it.
        if (worst < 0.95f) why = worstWhy;
        string say = value > 0.85f ? "" : why;

        if (value < Ask) { if (lowSince < 0) lowSince = v.Now; } else lowSince = -1;
        bool soon = when is { } w && worst < 0.75f && w < 12f && what.Length > 0;
        bool need = speed > 1f && (lowSince >= 0 && v.Now - lowSince > 0.4 || soon && value < Enough);
        if (need) { asked = true; asking = v.Now; betterSince = -1; }
        else if (asked)
        {
            if (value > Enough || speed < 0.5f) { if (betterSince < 0) betterSince = v.Now; } else betterSince = -1;
            if (betterSince >= 0 && v.Now - betterSince > 1.5 || v.Now - asking > 8) asked = false;
        }
        if (!asked) { told = ""; return new(value, say, null, 0f); }
        float ahead = when is { } t && soon ? t : 0f;
        if (need) told = ahead >= 1.5f ? what : say.Length > 0 ? say : why;
        return new(value, say, ahead >= 1.5f ? $"in {ahead:F0} s: take over, {told}" : $"take over: {told}", ahead);
    }
}
