namespace Autonomy;

/// <summary>Somebody on the road, as seen from the truck.</summary>
/// <param name="Along">Metres from the truck's front bumper to its middle, ahead positive.</param>
/// <param name="Side">Metres to the right of the middle of the truck's own lane.</param>
/// <param name="Speed">m/s the way the truck drives; below 0 it comes towards you.</param>
public readonly record struct RoadUser(int Id, float Along, float Side, float Speed, float Length);

/// <summary>What Courtesy looks at each tick.</summary>
/// <param name="Limit">Speed limit in m/s, 0 when unknown.</param>
/// <param name="Rig">Length of truck and trailers together, metres.</param>
/// <param name="Blinker">-1 left, 1 right, 0 off (or hazards).</param>
/// <param name="Hazards">The hazard lights are on now, whoever put them on.</param>
/// <param name="Changing">Side of a lane change under way (from the moment it begins until it is in the new lane), 0 none.</param>
/// <param name="WrongSide">You are in the other direction's lane yourself (overtaking).</param>
/// <param name="Bend">1/m of the road ahead: in a bend an oncoming car seems to be in your lane when it is not.</param>
public readonly record struct CourtesyView(double Now, float Speed, float Limit, float Rig, int Blinker, bool Hazards, int Changing, bool WrongSide, float Bend, IReadOnlyList<RoadUser> Others);

/// <summary>What it wants. Hazard: on or off now, null when it has no wish (leave the lights as the driver has them).</summary>
/// <param name="Flash">Flash the high beam once, now.</param>
/// <param name="Horn">Sound the horn briefly, now.</param>
public readonly record struct CourtesyOut(bool? Hazard, bool Flash, bool Horn, string Reason);

/// <summary>
///  The small signals between drivers: hazard lights at the tail of a queue until somebody has stopped behind you, two
///  blinks of thanks for being let in, and a flash or the horn for someone coming at you in your lane. It only decides;
///  each has a pause after it so that it never becomes a habit. Hazard lights hide the indicator from the other helpers, so it
///  never wants them while the indicator is on.
/// </summary>
public sealed class Courtesy
{
    /// <summary>One blink of the hazard lights, on and off (seconds).</summary>
    public float Blink { get; init; } = 0.8f;
    public bool Tails { get; init; } = true;
    public bool Thanks { get; init; } = true;
    public bool Warn { get; init; } = true;

    private const float Fast = 60f / 3.6f, LaneHalf = 1.9f;

    private readonly Queue<(double T, float V)> speeds = new();
    private readonly Dictionary<int, Queue<(double T, double At)>> places = new();
    private readonly List<RoadUser> others = new();
    private double gone, before = double.MinValue;      // metres driven, and the time of the last tick
    private double queueSince = -1;
    private bool warning;
    private double warnedAt, warnedUntil = -1000, calmSince = -1;

    private int side;
    private readonly Dictionary<int, (float Fastest, float Beside, bool Eased)> watched = new();
    private float began;                    // your own speed when the change began
    private double thankFrom = -1, thankedAt = -1000, owedAt = -1000;

    private int comer = -1;
    private double comingSince, flashedAt = -1000, hornAt = -1000;

    public CourtesyOut Step(in CourtesyView v)
    {
        speeds.Enqueue((v.Now, v.Speed));
        while (speeds.Count > 0 && (v.Now - speeds.Peek().T > 8 || v.Now < speeds.Peek().T)) speeds.Dequeue();
        Follow(v);

        var (flash, horn, why) = Warn ? Oncoming(v) : default;
        string reason = why ?? "";
        bool? hazard = null;
        if (Tails && Tail(v) is { } tail) (hazard, reason) = (tail.On, reason.Length > 0 ? reason : tail.Why);
        if (Thanks && Thank(v) && hazard == null) (hazard, reason) = (true, reason.Length > 0 ? reason : "thanks for letting us in");
        else if (hazard == null && thankedAt == v.Now) hazard = false;      // the two blinks are over
        return new(hazard, flash, horn, reason);
    }

    // Speeds of the others as they come jump about: when the game stutters all of them seem to brake at once (22 Dec 01:20:27,
    // 42 to 17 km/h and back). How far each moved against the truck in the last two seconds does not.
    private void Follow(in CourtesyView v)
    {
        double dt = before == double.MinValue ? 0 : v.Now - before;
        if (dt is < 0 or > 1.5) { places.Clear(); dt = 0; }
        before = v.Now;
        gone += v.Speed * dt;
        others.Clear();
        foreach (var o in v.Others)
        {
            if (!places.TryGetValue(o.Id, out var been)) places[o.Id] = been = new();
            double at = gone + o.Along;
            // The game gives a number that has become free to somebody else.
            if (been.Count > 0 && Math.Abs(at - been.Last().At) > 8 + 60 * dt) been.Clear();
            been.Enqueue((v.Now, at));
            while (v.Now - been.Peek().T > 2) been.Dequeue();
            var (t, from) = been.Peek();
            others.Add(v.Now - t > 0.8 ? o with { Speed = (float)((at - from) / (v.Now - t)) } : o);
        }
        if (places.Count > 300) places.Clear();
    }

    // Hazard lights at the end of a queue, or standing where nobody expects it. Null: no wish. On false once: it put them on, now they go off again.
    private (bool On, string Why)? Tail(in CourtesyView v)
    {
        // The nearest vehicle behind in this lane, and how fast it comes closer.
        float gap = 999f, closing = 0f, ahead = 999f, theirs = 0f;
        foreach (var o in others)
        {
            if (MathF.Abs(o.Side) > LaneHalf || o.Speed < -2f) continue;
            float behind = -v.Rig - (o.Along + o.Length / 2f), front = o.Along - o.Length / 2f;
            if (behind > -2f && behind < gap) (gap, closing) = (behind, o.Speed - v.Speed);
            if (front > -1f && front < ahead) (ahead, theirs) = (front, o.Speed);
        }
        if (warning)
        {
            bool followed = gap < 35f && closing < 4f, moving = v.Speed > 35f / 3.6f && v.Speed >= Ago(v.Now, 2) - 0.2f;
            if (!followed && !moving) calmSince = -1;
            else if (calmSince < 0) calmSince = v.Now;
            if (v.Blinker == 0 && !(calmSince >= 0 && v.Now - calmSince > 2) && v.Now - warnedAt < 60) return (true, "tail of a queue: warning whoever comes from behind");
            warning = false;
            warnedUntil = v.Now;
            return (false, v.Blinker != 0 ? "indicator on: hazard lights off" : followed ? "someone has stopped behind: hazard lights off" : moving ? "moving again: hazard lights off" : "hazard lights off");
        }
        if (v.Blinker != 0 || v.Hazards || v.Changing != 0 || v.Now - warnedUntil < 45) return null;

        // Braked hard, from a fast road's speed, for something in this lane that stands or crawls. A car that only drives
        // slowly is no queue: you will be moving with it in a moment.
        float fastest = Fastest(), second = Ago(v.Now, 1);
        bool hard = second - v.Speed > 2f, road = fastest > Fast && (v.Limit <= 0f || v.Limit > Fast);
        bool queue = ahead < 90f && theirs < 4f && v.Speed < 0.75f * fastest && v.Speed < 15f;
        if (!queue) queueSince = -1;
        else if (queueSince < 0) queueSince = v.Now;
        // Or it stands on a fast road all of a sudden, whatever the reason (after a crash too).
        bool stuck = road && MathF.Abs(v.Speed) < 1.5f && Ago(v.Now, 5) > 0.7f * Fast;
        if (!stuck && !(hard && road && queue && v.Now - queueSince >= 0.3)) return null;
        bool alone = gap > 80f, rushing = gap > 5f && closing > 6f && gap / closing < 9f;
        if (!alone && !rushing) return null;
        warning = true;
        warnedAt = v.Now;
        calmSince = -1;
        return (true, rushing ? (stuck ? "stopped" : "braking hard for a queue") + ", someone comes up fast behind" : (stuck ? "stopped" : "braking hard for a queue") + " on a fast road, nobody behind yet");
    }

    // Two blinks after a lane change for the one behind who slowed down for it.
    private bool Thank(in CourtesyView v)
    {
        int now = v.Changing != 0 ? v.Changing : 0;
        if (now != 0 && now != side) { watched.Clear(); began = v.Speed; }
        if (now != 0)
        {
            foreach (var o in others)
            {
                // In the lane it goes to, from beside the rig to 45 m behind it.
                float nose = -v.Rig - (o.Along + o.Length / 2f);
                bool there = o.Speed > 5f && nose is > -12f and < 45f && (now < 0 ? o.Side is < -LaneHalf and > -5.6f : o.Side is > LaneHalf and < 5.6f);
                if (!watched.TryGetValue(o.Id, out var w))
                {
                    if (there) watched[o.Id] = (o.Speed, nose, false);
                    continue;
                }
                // It was as fast as you or faster and has given up speed, more than you did yourself.
                float fastest = MathF.Max(w.Fastest, o.Speed), gave = fastest - o.Speed;
                bool eased = w.Eased || gave > 2f && fastest > v.Speed && o.Speed < v.Speed + 4f && began - v.Speed < gave - 1f;
                watched[o.Id] = (fastest, w.Beside, eased);
            }
        }
        else if (side != 0)
        {
            // Done: is the one who eased off behind now, in what is your lane?
            foreach (var o in others)
                if (watched.TryGetValue(o.Id, out var w) && w.Eased && MathF.Abs(o.Side) < LaneHalf + 0.6f && -v.Rig - (o.Along + o.Length / 2f) is > 1f and < 60f) owedAt = v.Now;
            watched.Clear();
        }
        side = now;

        if (thankFrom >= 0)
        {
            if (v.Now - thankFrom < 2 * Blink && v.Blinker == 0) return true;
            thankFrom = -1;
            thankedAt = v.Now;
            return false;
        }
        // Once the indicator has been off for a moment, and only while it still makes sense.
        if (v.Now - owedAt > 5 || v.Now - thankedAt < 60 || v.Now - owedAt < 0.6 || v.Blinker != 0 || v.Hazards || v.Speed < 8f || warning) return false;
        owedAt = -1000;
        thankFrom = v.Now;
        return true;
    }

    // Someone coming at you in your own lane.
    private (bool Flash, bool Horn, string? Why) Oncoming(in CourtesyView v)
    {
        int id = -1;
        float soonest = 99f;
        if (!v.WrongSide && v.Speed > 3f && v.Changing == 0)
            foreach (var o in others)
            {
                float front = o.Along - o.Length / 2f;
                // The further off, the less can be said about which lane it is in; in a bend nothing at all.
                float room = 1.3f - MathF.Abs(v.Bend) * front * front * 0.5f;
                if (o.Speed > -4f || front < 2f || front > 140f || room < 0.3f || MathF.Abs(o.Side) > room) continue;
                float t = front / (v.Speed - o.Speed);
                if (t < soonest) (soonest, id) = (t, o.Id);
            }
        if (id < 0) { comer = -1; return default; }
        if (id != comer) (comer, comingSince) = (id, v.Now);
        // Half a second of it: cars that cross over or swing round something are gone by then.
        if (v.Now - comingSince < 0.5 || soonest > 6f) return default;
        if (soonest < 2.5f && v.Now - hornAt > 10)
        {
            hornAt = flashedAt = v.Now;
            return (true, true, $"oncoming in your lane, {soonest:F1} s away: horn");
        }
        if (v.Now - flashedAt > 10)
        {
            flashedAt = v.Now;
            return (true, false, $"oncoming in your lane, {soonest:F1} s away: flashing");
        }
        return default;
    }

    private float Fastest()
    {
        float most = 0f;
        foreach (var (_, s) in speeds) most = MathF.Max(most, s);
        return most;
    }

    private float Ago(double now, double seconds)
    {
        float s = speeds.Count > 0 ? speeds.Peek().V : 0f;
        foreach (var (t, v) in speeds) if (now - t >= seconds) s = v; else break;
        return s;
    }
}
