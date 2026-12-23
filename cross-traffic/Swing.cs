using System.Numerics;

namespace CrossTraffic;

/// <summary>One trailer: where its axles are, metres from its hitch to them, and from them back to the next hitch.</summary>
public readonly record struct Tow(Vector2 Axle, float Length, float Back = 0f);

/// <summary>The rig now. Lengths in metres, curvatures 1/m with right positive.</summary>
/// <param name="FrontToAxle">Front bumper to the drive axle.</param>
/// <param name="AxleToHook">Drive axle forward to the hitch.</param>
/// <param name="Most">Sharpest curvature the truck can or may drive.</param>
/// <param name="Rate">How fast the curvature can change, per second.</param>
/// <param name="LeftRoom">Metres the front may go left of the line before it is in the other direction's way.</param>
public readonly record struct SwingView(Vector2 Front, Vector2 Forward, float Speed, float Curvature, float FrontToAxle, float AxleToHook,
                                        IReadOnlyList<Tow> Trailers, float Most, float Rate, float LeftRoom = 1.6f);

/// <param name="Curvature">What to steer now.</param>
/// <param name="Front">Metres off the line the front gets at worst, and the last trailer's axles, right positive.</param>
/// <param name="Tightest">Sharpest curvature soon, for the speed.</param>
/// <param name="NoRoom">Even the best way takes the trailer far off the lane.</param>
public readonly record struct SwingPlan(float Curvature, float Front, float Trailer, float Tightest, bool NoRoom);

/// <summary>
///  Steering along the green line at low speed with the trailer in mind. 21 Dec 23:49, at a filling station: 2.9 m left of the
///  line, the wheel still went left, because the line bent left ahead, and the trailer was heading for the
///  scenery on the inside. This drives the whole rig along the line in thought, some two hundred ways, 20 to 36 m far, and picks the way
///  that keeps the front and the trailer's axles closest to it together: wide into a corner, and back to the line first when off it.
/// </summary>
public sealed class Swing
{
    public const float Fastest = 40f / 3.6f;     // above this bends are wide enough for the plain way
    private const float First = 6f, Second = 14f; // metres the first two of the three curvatures last
    private const float Lag = 0.3f;               // s from the wheel to the truck turning, measured
    private float a, b, c;                        // last plan
    private Vector2[] line = Array.Empty<Vector2>(), dirs = Array.Empty<Vector2>();

    private float was;
    private int round;

    private readonly List<Vector2> trail = new();   // the line where the front has been

    /// <summary>
    ///  Call every tick. The green line starts at the front bumper, and the trailer is still on the part behind it:
    ///  without this, in a bend, it would be measured against a straight line it never drove.
    /// </summary>
    public void Passed(LanePath lane, Vector3 front)
    {
        if (lane.Locate(front) is not { } here || MathF.Abs(here.Side) > HeldLine.FarSlow) return;
        var (p, d) = lane.At(here.Along);
        if (trail.Count > 0 && Vector2.DistanceSquared(trail[^1], p) > 400f) trail.Clear();             // somewhere else altogether
        while (trail.Count > 0 && Vector2.Dot(trail[^1] - p, d) > -0.2f) trail.RemoveAt(trail.Count - 1); // backed up
        if (trail.Count == 0 || Vector2.DistanceSquared(trail[^1], p) >= 1f) trail.Add(p);
        if (trail.Count > 70) trail.RemoveAt(0);
    }

    public void Reset() { a = b = c = was = 0f; round = 0; }

    public SwingPlan? Plan(LanePath lane, in SwingView v)
    {
        if (lane.Locate(new Vector3(v.Front.X, lane.Points[0].Y, v.Front.Y)) is not { } here) return null;
        float tail = v.FrontToAxle + v.Trailers.Sum(t => t.Length + t.Back);
        float reach = Math.Clamp(12f + 0.6f * tail + 1.5f * MathF.Abs(v.Speed), 20f, 36f);
        Sample(lane, here.Along - tail - 6f, here.Along + reach + 6f);
        if (line.Length < 8) return null;

        float most = v.Most, best = float.MaxValue;
        (float A, float B, float C) pick = (a, b, c);
        void Try(float x, float y, float z, in SwingView view)
        {
            (x, y, z) = (Math.Clamp(x, -most, most), Math.Clamp(y, -most, most), Math.Clamp(z, -most, most));
            float cost = Run(view, reach, x, y, z).Cost;
            if (cost < best) (best, pick) = (cost, (x, y, z));
        }
        Try(a, b, c, v);
        // The last plan is nearly right: all the other ways only twice a second, or when it has stopped being any good.
        if (++round % 5 == 1 || best > 1.5f * was + 5f)
        for (int i = -3; i <= 3; i++)
            for (int j = -2; j <= 2; j++)
                for (int k = -2; k <= 2; k++)
                    Try(most * i / 3f, most * j / 2f, most * k / 2f, v);
        for (float step = most / 4f; step > most / 150f; step /= 2f)
        {
            var (x, y, z) = pick;
            Try(x - step, y, z, v); Try(x + step, y, z, v);
            (x, y, z) = pick;
            Try(x, y - step, z, v); Try(x, y + step, z, v);
            (x, y, z) = pick;
            Try(x, y, z - step, v); Try(x, y, z + step, v);
        }
        (a, b, c) = pick;
        was = best;
        var r = Run(v, reach, a, b, c);
        return new SwingPlan(a, r.Front, r.Trailer, MathF.Max(MathF.Abs(a), MathF.Abs(b)), MathF.Abs(r.Trailer) > 3.2f && MathF.Abs(r.Trailer) > MathF.Abs(r.TrailerNow) + 0.6f);
    }

    private (float Cost, float Front, float Trailer, float TrailerNow) Run(in SwingView v, float reach, float x, float y, float z)
    {
        const float ds = 1f;
        Vector2 dir = Vector2.Normalize(v.Forward), axle = v.Front - dir * v.FrontToAxle;
        Span<Vector2> tows = stackalloc Vector2[v.Trailers.Count];
        for (int i = 0; i < tows.Length; i++) tows[i] = v.Trailers[i].Axle;
        float k = v.Curvature, speed = MathF.Max(MathF.Abs(v.Speed), 2.5f), change = v.Rate / speed * ds, dead = speed * Lag;
        float cost = 0f, front = 0f, trailer = 0f, now = 0f;
        int fi = 0, ai = 0, ti = 0;
        for (float s = 0f; s < reach; s += ds)
        {
            float want = s < First ? x : s < Second ? y : z;
            if (s >= dead) k += Math.Clamp(want - k, -change, change);
            float turn = k * ds;
            dir = Vector2.Normalize(dir * MathF.Cos(turn) + new Vector2(-dir.Y, dir.X) * MathF.Sin(turn));
            axle += dir * ds;
            float f = Off(axle + dir * v.FrontToAxle, ref fi), d = Off(axle, ref ai);
            cost += f * f + Edge(f, 1.1f) * 5f + (f < -v.LeftRoom ? (f + v.LeftRoom) * (f + v.LeftRoom) * 40f : 0f) + 0.2f * d * d;
            if (MathF.Abs(f) > MathF.Abs(front)) front = f;

            // Each trailer's axles are drawn after its hitch.
            Vector2 hitch = axle + dir * v.AxleToHook, way = dir;
            for (int i = 0; i < tows.Length; i++)
            {
                Vector2 back = tows[i] - hitch;
                back = back.LengthSquared() < 0.01f ? -way : Vector2.Normalize(back);
                tows[i] = hitch + back * v.Trailers[i].Length;
                float fold = MathF.Acos(Math.Clamp(Vector2.Dot(-back, way), -1f, 1f));
                if (fold > 1.05f) cost += (fold - 1.05f) * (fold - 1.05f) * 60f;
                way = -back;
                hitch = tows[i] + back * v.Trailers[i].Back;
            }
            if (tows.Length > 0)
            {
                float t = Off(tows[^1], ref ti);
                cost += t * t + Edge(t, 1.1f) * 5f;
                if (s < ds) now = t;
                if (MathF.Abs(t) > MathF.Abs(trailer)) trailer = t;
            }
        }
        // Where it ends up matters most: beside the line and along it.
        Vector2 along = dirs[Math.Min(fi, dirs.Length - 1)];
        float angle = MathF.Atan2(dir.X * along.Y - dir.Y * along.X, Vector2.Dot(dir, along));
        cost += 25f * angle * angle + 6f * (x - a) * (x - a) / (v.Most * v.Most + 1e-6f);   // no change of mind for next to nothing
        return (cost, front, trailer, now);
    }

    private static float Edge(float off, float free) => MathF.Abs(off) > free ? (MathF.Abs(off) - free) * (MathF.Abs(off) - free) : 0f;

    /// <summary>Metres right of the line, looking on from where the last look ended.</summary>
    private float Off(Vector2 p, ref int i)
    {
        while (i + 1 < line.Length && Vector2.DistanceSquared(line[i + 1], p) <= Vector2.DistanceSquared(line[i], p)) i++;
        // The first look may start well behind: the nearest point is never uphill for long.
        if (i == 0)
            for (int n = 1; n < Math.Min(line.Length, 60); n++)
                if (Vector2.DistanceSquared(line[n], p) < Vector2.DistanceSquared(line[i], p)) i = n;
        Vector2 d = p - line[i], along = dirs[i];
        return along.X * d.Y - along.Y * d.X;
    }

    // The line every metre; before its start, where the front has been, and straight on backwards from there.
    private void Sample(LanePath lane, float from, float to)
    {
        int n = (int)(to - from) + 1;
        if (line.Length != n) (line, dirs) = (new Vector2[n], new Vector2[n]);
        var (p0, d0) = lane.At(0f);
        float end = LaneSight.Length(lane);
        var (p1, d1) = lane.At(end);
        var behind = new List<Vector2> { p0 };
        int last = trail.Count - 1;
        while (last >= 0 && Vector2.Dot(trail[last] - p0, d0) > -0.5f) last--;
        if (last >= 0 && Vector2.DistanceSquared(trail[last], p0) < 36f)
            for (; last >= 0; last--) behind.Add(trail[last]);
        Vector2 Behind(float back)
        {
            for (int i = 0; i + 1 < behind.Count; i++)
            {
                float piece = Vector2.Distance(behind[i], behind[i + 1]);
                if (back <= piece) return Vector2.Lerp(behind[i], behind[i + 1], back / MathF.Max(piece, 0.01f));
                back -= piece;
            }
            Vector2 way = behind.Count > 1 ? Vector2.Normalize(behind[^2] - behind[^1]) : d0;
            return behind[^1] - way * back;
        }
        for (int i = 0; i < n; i++)
        {
            float d = from + i;
            (line[i], dirs[i]) = d < 0f ? (Behind(-d), Vector2.Normalize(Behind(MathF.Max(-d - 2f, 0f)) - Behind(-d + 2f))) : d > end ? (p1 + d1 * (d - end), d1) : lane.At(d);
        }
    }
}

/// <summary>
///  How sharply this truck turns per unit of steering, from the wheel itself. Measured on 19-21 Dec: 0.15 to 0.16 from 10 to
///  130 km/h and up to full lock. What lane assist asks for is a poor guide: the wheel follows only about half of it, and
///  taking the truck to steer softer at speed gave half as much wheel again as needed at 104 km/h (21 Dec 23:58:02).
/// </summary>
public sealed class WheelGain
{
    private readonly Queue<(double T, float S)> wheel = new();
    private double sxy = -0.16 * 1.5, sxx = 1.5;

    public float Value => Math.Clamp((float)(sxy / sxx), -0.3f, -0.08f);

    public void Seen(double now, float speed, float steer, float curvature)
    {
        wheel.Enqueue((now, steer));
        while (wheel.Count > 0 && now - wheel.Peek().T > 0.45) wheel.Dequeue();
        if (speed is < 2f or > 14f || wheel.Count < 3) return;
        float then = wheel.Peek().S;
        // Only with the wheel held about still, or the lag blurs it.
        if (MathF.Abs(then) < 0.06f || MathF.Abs(then - steer) > 0.08f || MathF.Abs(curvature) > 0.3f) return;
        sxy = sxy * 0.998 + then * curvature;
        sxx = sxx * 0.998 + then * then;
    }
}
