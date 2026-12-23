using System.Numerics;

namespace CrossTraffic;

/// <summary>An emergency lane beside a road's outermost lane: metres from that lane's middle to its own, and how wide.</summary>
public readonly record struct Strip(Vector3[] Lane, float Across, float Width);

/// <summary>A vehicle beside the lane: its middle, metres ahead of your bumper and right of the lane's middle, m/s along it.</summary>
public readonly record struct NearCar(float Along, float Side, float Speed, float Length)
{
    public float Rear => Along - Length / 2f;
    public float Front => Along + Length / 2f;
}

/// <summary>
///  The emergency lane, from the map: motorways have 3.5 m beside the outer lane (all but 2 of 390 places looked up along
///  the drives of 19-21 Dec), unless the shoulder is marked blocked or a railing stands in it.
/// </summary>
public static class Shoulder
{
    public const float LaneHalf = 2.25f;   // the game's lanes are 4.5 m
    public const float Needed = 2.9f;      // the truck is 2.55

    /// <param name="rails">Metres outside the shoulder's outer edge; below 0 it stands on the shoulder.</param>
    public static float Usable(float space, bool blocked, IEnumerable<float> rails)
    {
        if (blocked) return 0f;
        foreach (float r in rails) if (r < 0f) space = MathF.Min(space, MathF.Max(space + r, 0f));
        return space;
    }

    /// <summary>
    ///  The outermost lane of one half of a road, the way it is driven, and whether that is the game's right half.
    ///  ETS2LA lists the halves of a two-way road the other way round than the game (measured on 319 places of real drives:
    ///  "right" lies left of the nodes and is driven against them) but not those of a one-way road, so go by where the lanes lie.
    /// </summary>
    public static (Vector3[] Lane, Vector3[] Driven, bool Right) Outer(IReadOnlyList<Vector3[]> lanes, Vector3 middle, bool twoWay, bool listedRight)
    {
        int m = lanes[0].Length / 2;
        Vector3 a = lanes[0][Math.Max(m - 1, 0)], b = lanes[0][Math.Min(m + 1, lanes[0].Length - 1)];
        var over = Vector2.Normalize(new Vector2(-(b.Z - a.Z), b.X - a.X));     // to the right of the nodes
        float Off(Vector3[] l) => Vector2.Dot(new Vector2(l[l.Length / 2].X - middle.X, l[l.Length / 2].Z - middle.Z), over);
        bool right = twoWay ? lanes.Average(Off) > 0f : listedRight;
        var outer = right ? lanes.MaxBy(Off)! : lanes.MinBy(Off)!;
        return (outer, right ? outer : outer.Reverse().ToArray(), right);
    }

    /// <summary>How far ahead there is one beside this lane without a break, and where.</summary>
    public static (float Length, float Across, float Width) Ahead(LanePath lane, IReadOnlyList<Strip> strips, float reach)
    {
        const float step = 6f;
        float length = 0f, across = 0f, width = 0f, end = MathF.Min(reach, LaneSight.Length(lane));
        for (float d = 0f; d <= end; d += step)
        {
            var (p, way) = lane.At(d);
            Strip? here = null;
            foreach (var s in strips)
                if (Near(s.Lane, p, way, 0.9f)) { here = s; break; }
            if (here is not { } strip)
            {
                if (d - length > 10f) break;       // road pieces do not always meet to the metre
                continue;
            }
            if (width == 0f) (across, width) = (strip.Across, strip.Width);
            else if (strip.Width < width - 0.4f || MathF.Abs(strip.Across - across) > 0.6f) break;
            length = d;
        }
        return width == 0f || length < step ? default : (length, across, width);
    }

    private static bool Near(Vector3[] line, Vector2 p, Vector2 way, float within)
    {
        // Lines have a point every 4 m or so: skip those nowhere near.
        float far = Vector2.Distance(new(line[0].X, line[0].Z), p), whole = Vector2.Distance(new(line[0].X, line[0].Z), new(line[^1].X, line[^1].Z));
        if (far > whole * 1.6f + 20f) return false;
        for (int i = 0; i + 1 < line.Length; i++)
        {
            Vector2 a = new(line[i].X, line[i].Z), ab = new Vector2(line[i + 1].X, line[i + 1].Z) - a;
            float t = Math.Clamp(Vector2.Dot(p - a, ab) / MathF.Max(ab.LengthSquared(), 1e-4f), 0f, 1f);
            if (Vector2.DistanceSquared(a + ab * t, p) < within * within && Vector2.Dot(ab, way) > 0f) return true;    // never the one of the other direction
        }
        return false;
    }

    /// <summary>Nothing on it from behind the trailer to this far ahead, and nobody racing up on it.</summary>
    public static bool Free(IReadOnlyList<NearCar> cars, float across, float speed, float rig, float ahead)
    {
        foreach (var c in cars)
        {
            if (MathF.Abs(c.Side - across) > 2.75f || c.Rear > ahead) continue;
            if (c.Front > -rig - 3f) return false;
            if (c.Speed > speed + 1f && (-rig - c.Front) / (c.Speed - speed) < 6f) return false;
        }
        return true;
    }

    /// <summary>
    ///  Room to move back into the lane. In a crawling queue the cab only needs a hole it fits in: they brake for a nose.
    ///  At speed the whole rig does, with nobody catching up.
    /// </summary>
    /// <param name="nose">Waited long enough: a hole for the nose will do, as queue push does it.</param>
    public static bool LaneClear(IReadOnlyList<NearCar> cars, float speed, float rig, bool nose = false)
    {
        foreach (var c in cars)
        {
            if (MathF.Abs(c.Side) > 2.3f) continue;
            bool crawl = speed < 4.5f && c.Speed < 4.5f;
            if (crawl && nose)
            {
                if (c.Rear < 6f && c.Front > -1f) return false;
                continue;
            }
            float slower = MathF.Max(speed - c.Speed, 0f);
            if (c.Rear < (crawl ? 16f : 14f + speed + 3f * slower) && c.Front > (crawl ? -7f : -rig - 5f)) return false;
            float behind = -c.Front - (crawl ? 7f : rig + 5f);
            if (behind > 0f && c.Speed > speed + 0.5f && behind / (c.Speed - speed) < (crawl ? 3f : 6f)) return false;
        }
        return true;
    }
}

/// <param name="Side">Your bumper, metres right of the outer lane's middle.</param>
/// <param name="Length">Metres the emergency lane goes on ahead (0: none).</param>
/// <param name="Lost">The route is gone and nothing steers.</param>
/// <param name="RouteBack">The blue route is there again.</param>
/// <param name="Turnoff">Metres until the route leaves this road.</param>
/// <param name="Swerved">The evasive move has just put you there.</param>
public readonly record struct ShoulderView(
    double Now, bool Allowed, bool YouAct, float Speed, float Side, float Heading, float Rig, float Length, float Across, float Width,
    IReadOnlyList<NearCar> Cars, bool Lost, bool RouteBack, bool StopOn, bool JamOn, float Turnoff = 999f, bool Swerved = false,
    bool Wrong = false, bool AskedRight = false      // in the oncoming lane (Side is then from your own); your right signal is on
    );

/// <summary>Pedal: above 0 brakes, below 0 throttle, null leaves them alone. Signal: what the indicator should show; null: as it is.</summary>
public readonly record struct ShoulderOut(bool Steers, float? Pedal, int? Signal, string? Panel, string? Note, bool Home = false);

/// <summary>
///  Using the emergency lane: to stop there instead of in your lane when the route is lost, to pass a standing queue, and
///  after swerving onto it. Goes back when there is room in the lane.
/// </summary>
public sealed class ShoulderDrive
{
    public enum State { Off, Over, On, Back }
    public enum Reason { None, Lost, Jam, Swerve, Oncoming }
    public State Now { get; private set; }
    public Reason Why { get; private set; }
    public string Status { get; private set; } = "";
    public bool Active => Now != State.Off;
    public void Reset() => Off(null, 0, last);

    public const float Swing = 12f;               // m to the vehicle ahead needed to swing out of a queue
    private const float JamSpeed = 30f / 3.6f, Slow = 3.5f;
    private double last, lostSince = -1, jamSince = -1, heldFrom = -1, restUntil, clearSince = -1, backSince = -1, stoodSince = -1, wrongSince = -1, leftFlowAt = -100;
    private float from, to, over = 1f, gone;
    private bool toldClose;

    /// <summary>Metres right of the lane's middle to steer for, this far ahead.</summary>
    public float OffsetAt(float ahead)
    {
        float t = Math.Clamp((gone + ahead) / over, 0f, 1f);
        return from + (to - from) * (t * t * (3f - 2f * t));
    }

    private void Steer(float a, float b, float length) => (from, to, over, gone) = (a, b, length, 0f);

    public ShoulderOut Step(in ShoulderView v)
    {
        float dt = last > 0 ? (float)Math.Clamp(v.Now - last, 0, 0.2) : 0.05f;
        last = v.Now;
        gone += MathF.Max(v.Speed, 0f) * dt;
        var o = Core(v);
        Status = Now switch
        {
            State.Over => "moving over",
            State.On => Why == Reason.Lost ? "stopped there: route lost" : Why == Reason.Jam ? "passing the queue" : "on it after swerving",
            State.Back => Why == Reason.Oncoming ? "wrong lane, going back to your side" : "going back to the lane",
            _ => v.Length <= 0f ? "none here" : v.Width < Shoulder.Needed ? $"too narrow ({v.Width:F1} m)"
                : $"{v.Width:F1} m wide, " + (Shoulder.Free(v.Cars, v.Across, v.Speed, v.Rig, MathF.Min(v.Length, 100f)) ? $"free for {MathF.Min(v.Length, 100f):F0} m" : "taken"),
        };
        return o;
    }

    private ShoulderOut Off(string? note, double rest, double now)
    {
        bool was = Now != State.Off;
        (Now, Why) = (State.Off, Reason.None);
        (lostSince, jamSince, heldFrom, clearSince, backSince, wrongSince) = (-1, -1, -1, -1, -1, -1);
        restUntil = now + rest;
        return new(false, null, was ? 0 : null, null, note);
    }

    private ShoulderOut Core(in ShoulderView v)
    {
        if (!v.Allowed || v.YouAct)
            return Now == State.Off ? Off(null, 0, v.Now) : Off($"Emergency lane: {(v.YouAct ? "you took over" : "assists off")}, let go", 10, v.Now);
        bool good = v.Length > 0f && v.Width >= Shoulder.Needed;

        switch (Now)
        {
            case State.Off:
            {
                if (v.Swerved)
                {
                    (Now, Why) = (State.On, Reason.Swerve);
                    Steer(v.Side, v.Across, MathF.Max(v.Speed * 2f, 10f));
                    return new(true, null, null, "EMERGENCY LANE: on it, slowing down", "Emergency lane: on it after swerving");
                }
                if (v.Wrong) return WrongLane(v);
                wrongSince = -1;
                if (!v.Lost) lostSince = -1; else if (lostSince < 0) lostSince = v.Now;
                if (v.StopOn && good && v.Lost && v.Now - lostSince > 1.5)
                {
                    // As far as the green line is known (220 m) is far enough at any speed: it goes on looking while it stops.
                    float need = MathF.Min(40f + v.Speed * 3f + v.Speed * v.Speed / 6f, 200f);
                    bool cross = v.Side < -2.5f;     // from the lane beside, across the outer one
                    if (v.Length >= need && Shoulder.Free(v.Cars, v.Across, v.Speed, v.Rig, need) && (!cross || Shoulder.LaneClear(v.Cars, v.Speed, v.Rig)))
                    {
                        (Now, Why) = (State.Over, Reason.Lost);
                        Steer(v.Side, v.Across, Math.Clamp(v.Speed * 4f, 22f, 120f) * (cross ? 1.6f : 1f));
                        return new(true, null, 1, "ROUTE LOST: pulling over", $"Emergency lane: route lost and nothing steering at {v.Speed * 3.6f:F0} km/h, pulling over ({v.Width:F1} m wide, free for {v.Length:F0} m)");
                    }
                }
                return Queue(v, good);
            }

            case State.Over:
            {
                if (v.Length < 8f) return Off("Emergency lane: it ends here, let go. Steer yourself", 20, v.Now) with { Panel = "STEER YOURSELF: the emergency lane ends" };
                if (MathF.Abs(v.Side - v.Across) < 0.5f && MathF.Abs(v.Heading) < 0.12f)
                {
                    Now = State.On;
                    return On(v) with { Note = "Emergency lane: on it" };
                }
                float want = Why == Reason.Jam ? 3f : MathF.Max(MathF.Min(v.Speed, 14f), 5f);
                want = MathF.Min(want, Clear(v));
                return new(true, Pedal(v.Speed, want), 1, Why == Reason.Jam ? "QUEUE: moving onto the emergency lane" : "ROUTE LOST: pulling over", null);
            }

            case State.On: return On(v);

            case State.Back:
            {
                bool wrong = Why == Reason.Oncoming;
                string name = wrong ? "Wrong lane" : "Emergency lane";
                if (MathF.Abs(v.Side) < 0.6f && MathF.Abs(v.Heading) < 0.1f) return Off($"{name}: back in {(wrong ? "your" : "the")} lane", 30, v.Now) with { Home = wrong };
                if (v.Now - backSince > 40) return Off($"{name}: not back in the lane after 40 s, let go", 30, v.Now) with { Panel = "STEER YOURSELF" };
                float? pedal = null;
                foreach (var c in v.Cars)      // whoever is in the lane ahead
                    if (MathF.Abs(c.Side) < 2.3f && c.Rear is > -1f and < 60f && Reach(c.Rear - 4f, c.Speed) is var r && v.Speed > r) pedal = Pedal(v.Speed, r);
                if (pedal == null && v.Speed < 4f) pedal = Pedal(v.Speed, 4f);
                return new(true, pedal, wrong ? 1 : -1, wrong ? "WRONG LANE: going back to your side" : "EMERGENCY LANE: going back to the lane", null);
            }
        }
        return default;
    }

    // In the lane of the oncoming traffic: back to your own as soon as it is free, unless you are overtaking and nobody is coming.
    private ShoulderOut WrongLane(in ShoulderView v)
    {
        if (wrongSince < 0) wrongSince = v.Now;
        if (v.Now - wrongSince < (v.AskedRight ? 0.2 : 1.0)) return default;
        float room = 999f, theirs = 0f;
        bool passing = false;
        foreach (var c in v.Cars)
        {
            if (MathF.Abs(c.Side - v.Side) < 2.2f && c.Front > 0f && c.Rear < room) (room, theirs) = (MathF.Max(c.Rear, 0f), c.Speed);
            if (MathF.Abs(c.Side) < 2.3f && c.Front > -v.Rig - 3f && c.Rear < 120f && c.Speed > -1f && c.Speed < v.Speed - 1f && v.Speed > 5f) passing = true;
        }
        bool soon = room < 999f && (theirs < 2f && room < 60f || theirs < -2f && room / (v.Speed - theirs) < 9f);
        if (passing && !soon && !v.AskedRight) return default;
        // Nose to nose there is no room to swing out: the wrong-side recovery backs up first.
        if (v.Speed < 3f && room < 15f) return default;
        if (v.Speed > 0.5f) stoodSince = -1; else if (stoodSince < 0) stoodSince = v.Now;
        if (!Shoulder.LaneClear(v.Cars, v.Speed, v.Rig, stoodSince > 0 && v.Now - stoodSince > 6))
            return new(false, null, null, "WRONG LANE: waiting for a gap on your side", null);
        float over = Math.Clamp(v.Speed * 3f, 16f, 90f);
        // Clear of them (2.6 of 4.5 m over, 0.6 of the way) before they are here; at speed never sharper than 1.8 s.
        if (room < 999f) over = MathF.Min(over, MathF.Max((room - 3f) * v.Speed / MathF.Max(v.Speed - theirs, 1f) / 0.6f, MathF.Max(v.Speed * 1.8f, 14f)));
        (Now, Why, backSince) = (State.Back, Reason.Oncoming, v.Now);
        Steer(v.Side, 0f, over);
        return new(true, null, 1, "WRONG LANE: going back to your side", $"Wrong lane: driving on the oncoming side at {v.Speed * 3.6f:F0} km/h, going back to your own"
            + (room < 999f ? $" ({(theirs < -2f ? "oncoming" : "vehicle")} {room:F0} m ahead)" : ""));
    }

    private ShoulderOut On(in ShoulderView v)
    {
        if (MathF.Abs(to - v.Across) > 0.4f && v.Width > 0f) Steer(v.Side, v.Across, MathF.Max(v.Speed * 2f, 10f));
        if (v.Speed > 0.5f) stoodSince = -1; else if (stoodSince < 0) stoodSince = v.Now;
        bool clear = Shoulder.LaneClear(v.Cars, v.Speed, v.Rig, Why == Reason.Jam && stoodSince > 0 && v.Now - stoodSince > 12);

        if (Why == Reason.Lost)
        {
            if (!v.RouteBack) backSince = -1; else if (backSince < 0) backSince = v.Now;
            if (v.RouteBack && v.Now - backSince > 3)
            {
                if (!clear) return new(true, v.Speed < 0.3f ? 0.35f : 0.05f, -1, "ROUTE BACK: waiting for a gap to go back", null);
                return Return(v, "route back");
            }
            float stop = v.Speed * v.Speed / (2f * MathF.Max(v.Length - 10f, 1f));
            return new(true, v.Speed < 0.3f ? 0.35f : Math.Clamp(MathF.Max(1.2f, stop) / 35f, 0.03f, 0.4f), 1,
                       "PULLED OVER: route lost. Steer, or full throttle, to drive", null);
        }

        // Until the queue is passed, the emergency lane ends, or the route leaves.
        float rig = v.Rig;
        bool queue = v.Cars.Any(c => MathF.Abs(c.Side) < 2.3f && c.Speed < 8f && c.Front > -rig - 8f && c.Rear < 90f);
        if (queue) clearSince = -1; else if (clearSince < 0) clearSince = v.Now;
        string? must = v.Length < 120f ? $"it ends in {v.Length:F0} m" : v.Turnoff < 180f ? $"the route leaves in {v.Turnoff:F0} m"
                     : Why == Reason.Swerve ? "" : clearSince > 0 && v.Now - clearSince > 2 ? "queue passed" : null;
        if (must != null && clear) return Return(v, must);
        float want = MathF.Min(Why == Reason.Swerve ? MathF.Min(v.Speed, 50f / 3.6f) : JamSpeed, Clear(v));
        return new(true, Pedal(v.Speed, want), must != null ? -1 : 0, must is { Length: > 0 }
            ? $"EMERGENCY LANE: {must}, waiting for a gap to go back" : $"EMERGENCY LANE: {(Why == Reason.Jam ? "passing the queue" : "slowing down")}, {v.Length:F0} m left", null);
    }

    private ShoulderOut Return(in ShoulderView v, string why)
    {
        Now = State.Back;
        backSince = v.Now;
        Steer(v.Side, 0f, Math.Clamp(v.Speed * 3.5f, 18f, 100f));
        return new(true, null, -1, "EMERGENCY LANE: going back to the lane", "Emergency lane: going back to the lane" + (why == "" ? "" : ", " + why));
    }

    // Standing or crawling in a queue with the emergency lane free beside it.
    private ShoulderOut Queue(in ShoulderView v, bool good)
    {
        // A lane on the left that still moves is queue push's business.
        if (v.Cars.Any(c => c.Side is < -2.5f and > -7.5f && c.Speed > 4f && MathF.Abs(c.Along) < 60f)) leftFlowAt = v.Now;
        float gap = 999f, ahead = 0f;
        int slow = 0;
        foreach (var c in v.Cars)
        {
            if (c.Rear is < -1f or > 130f || c.Speed is > Slow or < -1f || c.Side is > 1.8f or < -7.5f) continue;
            slow++;
            if (MathF.Abs(c.Side) < 1.8f && c.Rear < gap) (gap, ahead) = (c.Rear, c.Speed);
        }
        bool jam = v.JamOn && good && gap < 45f && slow >= 3 && v.Now >= restUntil && MathF.Abs(v.Side) < 1.2f && v.Now - leftFlowAt > 12
                   && v.Length > 160f && v.Turnoff > 250f && Shoulder.Free(v.Cars, v.Across, v.Speed, v.Rig, 100f);
        if (!jam) { jamSince = heldFrom = -1; toldClose = false; return default; }

        // Coming up to it: stop far enough back to swing out.
        if (v.Speed > 0.4f && gap > Swing - 1f)
        {
            float limit = ahead + MathF.Sqrt(2f * 0.9f * MathF.Max(gap - Swing - 3f, 0f));
            if (v.Speed > limit + 0.3f)
                return new(false, Math.Clamp(0.04f + (v.Speed - limit) * 0.05f, 0.04f, 0.4f), null, "QUEUE: stopping short, room to use the emergency lane", null);
        }
        if (v.Speed > Slow) return default;
        if (jamSince < 0) jamSince = v.Now;
        if (v.Now - jamSince < 8)
            return gap < Swing + 3f ? new(false, 0.35f, null, "QUEUE: waiting a moment, then the emergency lane", null) : default;
        if (gap >= Swing)
        {
            (Now, Why) = (State.Over, Reason.Jam);
            Steer(v.Side, v.Across, Math.Clamp(gap * 1.05f, 13f, 28f));
            return new(true, null, 1, "QUEUE: moving onto the emergency lane", $"Emergency lane: standing queue, passing it there ({v.Width:F1} m wide, free for {v.Length:F0} m, {gap:F0} m to the vehicle ahead)");
        }
        // Too close to swing out: let the queue move off a little, for a while.
        if (heldFrom < 0) heldFrom = v.Now;
        if (v.Now - heldFrom < 45)
            return new(false, 0.35f, null, $"QUEUE: {gap:F0} m to the vehicle ahead, needs {Swing:F0} to swing out: waiting for it to move", null);
        if (toldClose) return default;
        toldClose = true;
        return new(false, null, null, null, $"Emergency lane: only {gap:F0} m to the vehicle ahead, too close to swing out; back up a little to use it");
    }

    // Speed at which it can still stop for the end of the emergency lane, and for anyone on it.
    private static float Clear(in ShoulderView v)
    {
        float limit = Reach(v.Length - 12f, 0f);
        foreach (var c in v.Cars)
            if (MathF.Abs(c.Side - v.Across) < 2.6f && c.Rear > -1f) limit = MathF.Min(limit, Reach(c.Rear - 8f, MathF.Max(c.Speed, 0f)));
        return limit;
    }

    private static float Reach(float room, float speed) => speed + MathF.Sqrt(2f * 1f * MathF.Max(room, 0f));

    private static float Pedal(float speed, float want) =>
        want < 0.3f && speed < 0.4f ? 0.35f
        : speed > want + 0.3f ? Math.Clamp((speed - want) * 0.05f, 0.03f, 0.4f)
        : speed < want - 0.3f ? -Math.Clamp(0.12f + (want - speed) * 0.1f, 0.12f, 0.5f) : 0.01f;
}

/// <param name="Heading">Radians the lane points right of the truck.</param>
/// <param name="FrontToAxle">Bumper to the axle it turns about.</param>
public readonly record struct EvadeView(
    double Now, bool On, bool Auto, bool YouAct, float Speed, float Gain, float Wheel, float Side, float Heading, float Bend, float FrontToAxle,
    float Rig, float Length, float Across, float Width, IReadOnlyList<NearCar> Cars);

public readonly record struct EvadeOut(bool Active, float Steer, float Brake, string? Panel, string? Note, bool Done = false);

/// <summary>
///  Onto the emergency lane when braking alone would hit the vehicle ahead, and only when there is time to get clear of it.
///  Also with the assists off, until you steer.
/// </summary>
public sealed class Evade
{
    // Braking measured on 19-22 Dec, by pedal: 0.1 gives 2.7 m/s², 0.25 about 6, 0.5 9.6, full 12.
    public const float Sideways = 3.3f;     // m/s²: a loaded trailer tips somewhere above 4
    private const float Firm = 11f;         // m/s² full braking
    private const float Along = 5.5f;       // m/s² while swerving
    private const float Lag = 0.3f;         // s from the wheel to the truck
    private double last, sureFrom = -1, since;
    private float steer, push;
    private bool auto;
    public bool Active { get; private set; }

    public void Reset() => (Active, sureFrom) = (false, -1);

    // Room to get onto it and stop there.
    private static float Stopping(float speed) => 15f + speed * speed / (2f * Along) + speed * 0.5f;

    /// <summary>Is braking no longer enough for this vehicle, and is there time to move this far aside instead?</summary>
    public static (bool Short, bool Fits) Judge(float gap, float closing, float clear, float whole)
    {
        if (closing < 5f || gap < 0f) return default;
        bool isShort = gap < closing * 0.3f + closing * closing / (2f * Firm);
        float root = closing * closing - 2f * Along * gap;
        float contact = root <= 0f ? 99f : (closing - MathF.Sqrt(root)) / Along;
        return (isShort, contact >= Time(clear, whole));
    }

    /// <summary>Seconds to get this far over, on the way to a move of <paramref name="whole"/> metres.</summary>
    public static float Time(float clear, float whole)
    {
        if (clear <= 0f) return 0f;
        clear = MathF.Min(clear, whole);
        float half = whole / 2f, all = 2f * MathF.Sqrt(whole / Sideways);
        return 2f * Lag + (clear <= half ? MathF.Sqrt(2f * clear / Sideways) : all - MathF.Sqrt(2f * (whole - clear) / Sideways));
    }

    public EvadeOut Step(in EvadeView v)
    {
        float dt = last > 0 ? (float)Math.Clamp(v.Now - last, 0.01, 0.2) : 0.05f;
        last = v.Now;
        if (Active)
        {
            if (v.YouAct || !v.On || v.Width <= 0f)
            {
                Active = false;
                return new(false, 0f, 0f, null, v.YouAct ? "Swerve: you took over, let go" : "Swerve: lost the lane, let go", false);
            }
            var o = Drive(v, dt);
            bool there = MathF.Abs(v.Side - v.Across) < 0.6f && MathF.Abs(v.Heading) < 0.03f && v.Now - since > 1;
            if (auto && there || v.Speed < 1f || v.Now - since > 25)
            {
                Active = false;
                return o with { Done = auto, Note = auto ? null : "Swerve: stopped, yours again" };
            }
            return o with { Panel = there && !auto ? "SWERVED: braking. Steer to take over" : "SWERVING onto the emergency lane" };
        }

        bool room = v.On && !v.YouAct && v.Width >= Shoulder.Needed && v.Speed > 40f / 3.6f && v.Side < v.Across - 1.5f && v.Side > -4.8f
                    && v.Length > MathF.Min(Stopping(v.Speed), 200f);
        if (!room) { sureFrom = -1; return default; }
        NearCar? hit = null;
        foreach (var c in v.Cars)
        {
            // In your lane or in the way you are moving, going your way or standing.
            if (c.Rear < 0f || c.Rear > 150f || c.Speed < -2f || MathF.Abs(c.Side) > 1.9f) continue;
            if (hit is not { } h || c.Rear < h.Rear) hit = c;
        }
        if (hit is not { } car) { sureFrom = -1; return default; }
        float clear = 2.9f + car.Side - v.Side;
        var (shortOf, fits) = Judge(car.Rear, v.Speed - car.Speed, clear, v.Across - v.Side);
        if (!shortOf || !fits || !Shoulder.Free(v.Cars, v.Across, v.Speed, v.Rig, Stopping(v.Speed))) { sureFrom = -1; return default; }
        if (sureFrom < 0) sureFrom = v.Now;
        if (v.Now - sureFrom < 0.09) return default;       // seen twice more: not one bad reading
        Active = true;
        auto = v.Auto;
        since = v.Now;
        (steer, push) = (v.Wheel, 0f);
        return Drive(v, dt) with
        {
            Panel = "SWERVING onto the emergency lane",
            Note = $"Swerve: vehicle {car.Rear:F0} m ahead, closing at {(v.Speed - car.Speed) * 3.6f:F0} km/h: braking alone would hit it, emergency lane free for {v.Length:F0} m",
        };
    }

    private EvadeOut Drive(in EvadeView v, float dt)
    {
        // Where the axle will be, and how fast it moves over, once the wheel answers.
        float sin = -MathF.Sin(v.Heading), speed = MathF.Max(v.Speed, 5f);
        float over = speed * sin + push * Lag, left = v.Across - (v.Side - v.FrontToAxle * sin) - speed * sin * Lag - 0.5f * push * Lag * Lag;
        // Slower, the same way over takes more seconds, not more wheel.
        float ease = MathF.Min(1f, speed / 14f), most = Sideways * ease * ease;
        float want = MathF.Sign(left) * MathF.Min(MathF.Sqrt(2f * 0.8f * most * MathF.Abs(left)), MathF.Abs(left) * 1.6f * ease);
        float force = Math.Clamp((want - over) * 3f * ease, -most, most);
        push += Math.Clamp(force - push, -14f * dt, 14f * dt);
        float target = (v.Bend + push / (speed * speed)) / v.Gain;
        steer += Math.Clamp(target - steer, -1.5f * dt, 1.5f * dt);
        return new(true, steer, v.Speed > 12f || !auto ? 0.25f : 0.06f, null, null);
    }
}
