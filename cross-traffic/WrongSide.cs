using System.Numerics;

namespace CrossTraffic;

/// <summary>A vehicle part near you: its centre from your front bumper (ahead, right), m/s along your heading, length.</summary>
public readonly record struct Near(float Ahead, float Right, float Speed, float Length, bool Facing);

/// <summary>
///  Offset: your bumper from the middle of your own lane, right positive (so on the wrong side it is negative); null when
///  there is no lane to go by. Heading: radians you point to the right of that lane.
/// </summary>
public readonly record struct WrongView(
    double Now, bool Enabled, bool Allowed, bool Busy, bool YouAct, float Speed, int Gear, float? Gain,
    float? Offset, float Heading, bool NewDamage, float RigLength, float X, float Z, IReadOnlyList<Near> Cars,
    bool Reversing = false,       // the recovery is busy with our back-off
    bool ReverseFailed = false);  // it could not, and is holding the truck itself

/// <summary>Pedals to own, the wheel to send (null: leave it), and how far to back up first (0: not).</summary>
public readonly record struct WrongOut(bool Owns, float Brake, float Throttle, float? Steer, float BackUp, bool Signal,
                                       string? Panel, string? Note);

/// <summary>
///  Stopped on the wrong side, nose to nose with a car (19 Dec 03:14: six minutes like that, our own collision brake
///  holding it). Backs off if the car is too close, then turns hard right at walking pace, indicating, and straightens
///  up in your own lane. Anything it cannot do ends in holding still and calling you.
/// </summary>
public class WrongSide
{
    public enum Phase { Idle, Backing, Pulling, Held }
    public const float Over = 2f;            // m left of your lane's middle that counts as the wrong side
    public const double Standing = 10;       // s stopped before it acts
    private const float Look = 5f;           // m ahead the steering aims
    private const float MaxBack = 10f, HalfWidth = 1.25f, RightLimit = 1.2f;
    private const float Rate = 1.5f;

    public Phase Now { get; private set; } = Phase.Idle;
    public string Status { get; private set; } = "watching";

    private double stoppedFrom = -1, since, last, moved, alarmed, stalledFrom = -1, notBefore;
    private float steer, lastX, lastZ, fromX, fromZ;
    private bool done, signalled;
    private string held = "";

    public WrongOut Step(in WrongView v)
    {
        double dt = Math.Clamp(v.Now - last, 0, 0.1);
        last = v.Now;
        // Once per spot: not again until you are 30 m away.
        if (done && Dist(v.X, v.Z, fromX, fromZ) > 30f) done = false;

        if (Now != Phase.Idle)
        {
            if (!v.Enabled || !v.Allowed || v.YouAct)
            {
                // Still stuck half a minute after you let go: it may try again.
                done = false;
                notBefore = v.Now + 30;
                return Release("Wrong side: you took over", false);
            }
            if (v.NewDamage && Now != Phase.Held) return Hold(v, "something got hit");
        }

        switch (Now)
        {
            case Phase.Idle:
                return Watch(v);

            case Phase.Backing:
                // The crash recovery does the reversing; this only waits for it to be back in drive.
                if (v.ReverseFailed) return Release("Wrong side: could not back up, the recovery is holding the truck", false);
                if (!v.Reversing && v.Gear > 0 && MathF.Abs(v.Speed) < 0.3f && v.Now - since > 1)
                {
                    if (Back(v) is float more && more > 1f) return Hold(v, "still too close after backing up");
                    Start(v);
                    return Pull(v, dt, "Wrong side: room made, pulling right");
                }
                if (v.Now - since > 40) return Hold(v, "backing up did not finish");
                return new WrongOut(false, 0f, 0f, 0f, 0f, true, null, null); // the wheel held straight: it is a trailer

            case Phase.Pulling:
                return Pull(v, dt, null);

            default:
            {
                string? again = null;
                if (v.Now - alarmed >= 20) { alarmed = v.Now; again = "Wrong side: still holding the truck, take over"; }
                return new WrongOut(true, 0.5f, 0f, steer, 0f, false, $"STOPPED, WRONG SIDE: {held}. Take over", again);
            }
        }
    }

    private WrongOut Watch(in WrongView v)
    {
        bool standing = MathF.Abs(v.Speed) < 0.5f;
        bool wrong = v.Offset is float o && o < -Over && MathF.Abs(v.Heading) < 0.8f;
        bool facing = false;
        foreach (var c in v.Cars)
            if (c.Facing && MathF.Abs(c.Speed) < 1f && MathF.Abs(c.Right) < 2.4f && c.Ahead - c.Length / 2 is > -2f and < 15f)
                facing = true;

        if (!v.Enabled || !v.Allowed || v.Busy || v.YouAct || done || v.Now < notBefore || !standing || !wrong || !facing || v.Gear < 0)
        {
            stoppedFrom = -1;
            Status = !v.Enabled ? "off" : !v.Allowed ? "off: assists not engaged"
                : done ? "done here; watching again once you have moved on" : "watching";
            return default;
        }
        if (stoppedFrom < 0) stoppedFrom = v.Now;
        double waited = v.Now - stoppedFrom;
        Status = $"wrong side, facing a stopped car: pulling right in {Math.Max(0, Standing - waited):F0} s";
        if (waited < Standing) return default;
        if (Beside(v)) { Status = "wrong side: waiting, something is on your right"; return default; }

        done = true;
        fromX = v.X; fromZ = v.Z;
        steer = 0f;
        signalled = true;
        float? back = Back(v);
        if (back == null) return Hold(v, "no room to get round the car in front");
        if (back > 0f)
        {
            Now = Phase.Backing;
            since = v.Now;
            Status = $"backing up {back:F1} m to make room";
            return new WrongOut(false, 0f, 0f, 0f, back.Value, true, null,
                                $"Wrong side: stopped facing a car, backing up {back:F1} m first");
        }
        Start(v);
        return Pull(v, 0, $"Wrong side: stopped facing a car {-v.Offset!.Value:F1} m left of your lane, pulling right");
    }

    private void Start(in WrongView v)
    {
        Now = Phase.Pulling;
        since = v.Now;
        moved = 0;
        stalledFrom = -1;
        lastX = v.X; lastZ = v.Z;
    }

    private WrongOut Pull(in WrongView v, double dt, string? note)
    {
        if (v.Offset is not float offset) return Hold(v, "lost your lane");
        moved += Dist(v.X, v.Z, lastX, lastZ);
        lastX = v.X; lastZ = v.Z;

        if (offset > RightLimit) return Hold(v, "too far to the right");
        if (v.Heading > 1f) return Hold(v, "pointing too far right");
        if (MathF.Abs(offset) < 0.6f && MathF.Abs(v.Heading) < 0.21f)
            return Release("Wrong side: back in your lane, handing over", true);
        if (v.Now - since > 45 || moved > 25) return Hold(v, "did not get back into your lane");

        float want = Steering(offset, v.Heading, v.Gain);
        steer += Math.Clamp(want - steer, -Rate * (float)dt, Rate * (float)dt);
        Status = $"pulling right, {-offset:F1} m to go";

        bool wait = Beside(v) || Blocked(v.Cars, offset, v.Heading, v.Gain, 0f, 1.5f, 0.2f);
        if (wait)
        {
            stalledFrom = -1;
            Status = "waiting: something in the way";
            return new WrongOut(true, 0.5f, 0f, steer, 0f, true, "WRONG SIDE: waiting, something is in the way", note);
        }
        // The wheel goes over first, standing still: the room was worked out for a full turn from the start.
        if (moved < 0.2f && MathF.Abs(want - steer) > 0.15f)
            return new WrongOut(true, 0.5f, 0f, steer, 0f, true, "WRONG SIDE: turning the wheel, take over any time", note);
        // Commanded but not moving: a kerb or a wall.
        if (MathF.Abs(v.Speed) > 0.2f) stalledFrom = -1;
        else if (stalledFrom < 0) stalledFrom = v.Now;
        else if (v.Now - stalledFrom > 7) return Hold(v, "not moving, something is stopping the truck");

        float throttle = v.Speed < 0.5f ? 0.3f : v.Speed < 0.9f ? 0.12f : 0f;
        float brake = v.Speed > 1.3f ? 0.3f : 0f;
        return new WrongOut(true, brake, throttle, steer, 0f, true, "WRONG SIDE: pulling right, take over any time", note);
    }

    /// <summary>Radians you point to the right of the lane (x, z directions).</summary>
    public static float HeadingOff(Vector2 forward, Vector2 along) =>
        -MathF.Atan2(forward.X * along.Y - forward.Y * along.X, Vector2.Dot(forward, along));

    /// <summary>Metres right of the straight line through <paramref name="from"/> going <paramref name="along"/>.</summary>
    public static float OffsetFrom(Vector2 at, Vector2 from, Vector2 along) => Vector2.Dot(at - from, new Vector2(-along.Y, along.X));

    /// <summary>Pure pursuit of your lane's middle, a few metres ahead. Negative turns right (the learned gain is negative).</summary>
    public static float Steering(float offset, float heading, float? gain)
    {
        float g = gain is float k && k < -0.05f ? k : -0.13f;
        float side = -offset - Look * MathF.Sin(heading);          // where the aim point is, right positive
        float curve = 2f * side / (Look * Look + side * side);
        if (heading > 0.75f && curve > 0f) curve = 0f;             // enough angle: no more turning in
        return Math.Clamp(curve / g, -1f, 1f);
    }

    /// <summary>Metres to back off so that the way round is clear; 0: go now; null: no way.</summary>
    private static float? Back(in WrongView v)
    {
        if (v.Offset is not float offset) return null;
        for (float back = 0f; back <= MaxBack; back += 0.5f)
            if (!Blocked(v.Cars, offset, v.Heading, v.Gain, back, 30f, 0.3f)) return back == 0f ? 0f : back + 0.5f;
        return null;
    }

    /// <summary>Would your front touch anything within the next <paramref name="reach"/> m of the way round?</summary>
    public static bool Blocked(IReadOnlyList<Near> cars, float offset, float heading, float? gain, float back, float reach, float margin)
    {
        float g = gain is float k && k < -0.05f ? k : -0.13f;
        // Your frame: x ahead, y right, from where the bumper is now.
        float x = -back, y = 0f, psi = 0f;
        float cos0 = MathF.Cos(heading), sin0 = MathF.Sin(heading);
        for (float s = 0f; s <= reach; s += 0.25f)
        {
            float off = offset + x * sin0 + y * cos0, head = heading + psi;
            float c = MathF.Cos(psi), n = MathF.Sin(psi);
            for (float side = -HalfWidth; side <= HalfWidth + 0.01f; side += HalfWidth / 2)
            {
                float px = x - n * side, py = y + c * side;
                foreach (var car in cars)
                    if (MathF.Abs(px - car.Ahead) < car.Length / 2 + margin && MathF.Abs(py - car.Right) < HalfWidth + margin
                        && car.Ahead + car.Length / 2 > 0f) return true;
            }
            if (MathF.Abs(off) < 0.6f && MathF.Abs(head) < 0.21f) return false; // back in the lane
            psi += g * Steering(off, head, gain) * 0.25f;
            x += 0.25f * MathF.Cos(psi);
            y += 0.25f * MathF.Sin(psi);
        }
        return false;
    }

    // Anything next to you on the side you are turning to, or coming up from behind on it.
    private static bool Beside(in WrongView v)
    {
        foreach (var c in v.Cars)
        {
            if (c.Right is < 1.6f or > 6.5f) continue;
            if (c.Ahead - c.Length / 2 < 1f && c.Ahead + c.Length / 2 > -v.RigLength) return true;
            if (!c.Facing && c.Speed > 1.5f && c.Ahead is > -45f and < 0f) return true;
        }
        return false;
    }

    private WrongOut Hold(in WrongView v, string why)
    {
        held = why;
        Now = Phase.Held;
        done = true;
        alarmed = v.Now;
        Status = $"holding the truck: {why}";
        return new WrongOut(true, 0.5f, 0f, steer, 0f, false, $"STOPPED, WRONG SIDE: {why}. Take over",
                            $"Wrong side: {why}, holding the truck");
    }

    // One last 0 for the wheel: the game keeps the last value it got.
    private WrongOut Release(string note, bool finished)
    {
        bool cancel = signalled;
        Now = Phase.Idle;
        signalled = false;
        steer = 0f;
        stoppedFrom = -1;
        Status = finished ? "done here; watching again once you have moved on" : "watching";
        return new WrongOut(false, 0f, 0f, 0f, 0f, false, null, cancel ? note : null);
    }

    private static float Dist(float ax, float az, float bx, float bz) => MathF.Sqrt((ax - bx) * (ax - bx) + (az - bz) * (az - bz));
}
