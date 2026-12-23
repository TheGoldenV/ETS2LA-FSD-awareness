using System.Globalization;
using System.Numerics;

namespace Autonomy;

/// <summary>How much is drawn on the road.</summary>
public enum ArDensity
{
    Off,
    /// <summary>The way ahead, the tight spot, the place to stop at and one line of text.</summary>
    Calm,
    /// <summary>Everything: laser hits, other vehicles, the swept corridor, sight at crossings, the route and lane lines.</summary>
    Full,
}

/// <summary>A colour, each part 0 to 1, not premultiplied.</summary>
public readonly record struct ArInk(float R, float G, float B, float A = 1f)
{
    public static ArInk Of(uint rgb, float a = 1f) => new((rgb >> 16 & 255) / 255f, (rgb >> 8 & 255) / 255f, (rgb & 255) / 255f, a);

    public ArInk Dim(float by) => this with { A = A * by };

    public static ArInk Mix(ArInk a, ArInk b, float t) =>
        new(a.R + (b.R - a.R) * t, a.G + (b.G - a.G) * t, a.B + (b.B - a.B) * t, a.A + (b.A - a.A) * t);

    /// <summary>Towards white, keeping how solid it is.</summary>
    public ArInk Light(float t) => Mix(this, new ArInk(1f, 1f, 1f, A), t);

    /// <summary>As ImGui stores it (alpha, blue, green, red from the top byte down).</summary>
    public uint Packed => Byte(A) << 24 | Byte(B) << 16 | Byte(G) << 8 | Byte(R);

    private static uint Byte(float v) => (uint)(Math.Clamp(v, 0f, 1f) * 255f + 0.5f);
}

/// <summary>
///  The colours of the drawing. One set for most people, one that also works with red-green colour blindness
///  (there the meanings differ in brightness and in blue against yellow, not in red against green).
/// </summary>
public sealed class ArPalette
{
    public required ArInk Go { get; init; }
    public required ArInk Slow { get; init; }
    public required ArInk Stop { get; init; }
    public required ArInk Shift { get; init; }
    public required ArInk Spot { get; init; }
    public required ArInk Car { get; init; }
    public required (float At, ArInk Ink)[] Ranges { private get; init; }
    public required (float At, ArInk Ink)[] Gaps { private get; init; }

    public static readonly ArPalette Normal = new()
    {
        Go = ArInk.Of(0x3D9BFF), Slow = ArInk.Of(0xFFB224), Stop = ArInk.Of(0xFF3B38), Shift = ArInk.Of(0xB565FF),
        Spot = ArInk.Of(0x34E0A1), Car = ArInk.Of(0xE6F1FF),
        Ranges = new[] { (2f, ArInk.Of(0xFF4338)), (6f, ArInk.Of(0xFF8A2B)), (12f, ArInk.Of(0xFFD83D)), (24f, ArInk.Of(0x63E07A)), (45f, ArInk.Of(0x25C3C9)) },
        Gaps = new[] { (0.10f, ArInk.Of(0xFF3B38)), (0.28f, ArInk.Of(0xFF8A2B)), (0.55f, ArInk.Of(0xFFD83D)), (0.95f, ArInk.Of(0x5BE38A)) },
    };

    public static readonly ArPalette Safe = new()
    {
        Go = ArInk.Of(0x4FA8F0), Slow = ArInk.Of(0xF5E34A), Stop = ArInk.Of(0xD5480A), Shift = ArInk.Of(0xF4F6FF),
        Spot = ArInk.Of(0xBFEFFF), Car = ArInk.Of(0xE6F1FF),
        Ranges = new[] { (2f, ArInk.Of(0xD5480A)), (6f, ArInk.Of(0xF29A2E)), (12f, ArInk.Of(0xF5E34A)), (24f, ArInk.Of(0xA9C7DD)), (45f, ArInk.Of(0x3F78D8)) },
        Gaps = new[] { (0.10f, ArInk.Of(0xD5480A)), (0.28f, ArInk.Of(0xF29A2E)), (0.55f, ArInk.Of(0xF5E34A)), (0.95f, ArInk.Of(0x6DB8F5)) },
    };

    /// <summary>Something solid this far away.</summary>
    public ArInk Range(float metres) => Between(Ranges, metres);

    /// <summary>This much air beside the truck.</summary>
    public ArInk Gap(float metres) => Between(Gaps, metres);

    private static ArInk Between((float At, ArInk Ink)[] steps, float x)
    {
        if (!(x > steps[0].At)) return steps[0].Ink; // also when it is not a number: assume the worst
        for (int i = 1; i < steps.Length; i++)
            if (x < steps[i].At)
                return ArInk.Mix(steps[i - 1].Ink, steps[i].Ink, (x - steps[i - 1].At) / (steps[i].At - steps[i - 1].At));
        return steps[^1].Ink;
    }
}

/// <summary>
///  A line on the ground with the distance along it. Points closer than 5 cm together and broken ones are left out,
///  so every piece has a direction. A value (a speed) may ride along with each point.
/// </summary>
public sealed class ArTrack
{
    public readonly Vector3[] Points;
    public readonly float[] Along;
    /// <summary>One per point, or empty when none were given (or not one per point).</summary>
    public readonly float[] Values;

    public static readonly ArTrack Empty = new(Array.Empty<Vector3>());

    public ArTrack(IReadOnlyList<Vector3> points, IReadOnlyList<float>? values = null)
    {
        bool valued = values != null && values.Count == points.Count;
        var kept = new List<Vector3>(points.Count);
        var along = new List<float>(points.Count);
        var with = new List<float>(valued ? points.Count : 0);
        for (int i = 0; i < points.Count; i++)
        {
            Vector3 p = points[i];
            if (!float.IsFinite(p.X + p.Y + p.Z)) continue;
            float step = kept.Count == 0 ? 0f : Flat(p - kept[^1]);
            if (kept.Count > 0 && step < 0.05f) continue;
            along.Add(kept.Count == 0 ? 0f : along[^1] + step);
            kept.Add(p);
            if (valued) with.Add(float.IsFinite(values![i]) ? values[i] : 0f);
        }
        Points = kept.ToArray();
        Along = along.ToArray();
        Values = with.ToArray();
    }

    public int Count => Points.Length;
    public float Length => Along.Length == 0 ? 0f : Along[^1];

    private static float Flat(Vector3 v) => MathF.Sqrt(v.X * v.X + v.Z * v.Z);

    private int Piece(float s)
    {
        int i = Array.BinarySearch(Along, s);
        return Math.Clamp(i < 0 ? ~i - 1 : i, 0, Math.Max(Along.Length - 2, 0));
    }

    /// <summary>The point this far along (held at the ends) and the way the line goes there. Needs two points.</summary>
    public (Vector3 At, Vector3 Forward) At(float s)
    {
        int i = Piece(s);
        float t = Math.Clamp((s - Along[i]) / (Along[i + 1] - Along[i]), 0f, 1f);
        Vector3 step = Points[i + 1] - Points[i];
        return (Points[i] + step * t, Vector3.Normalize(step with { Y = 0f }));
    }

    public float ValueAt(float s)
    {
        if (Values.Length == 0) return 0f;
        if (Values.Length == 1) return Values[0];
        int i = Piece(s);
        float t = Math.Clamp((s - Along[i]) / (Along[i + 1] - Along[i]), 0f, 1f);
        return Values[i] + (Values[i + 1] - Values[i]) * t;
    }

    /// <summary>
    ///  Where a point lies seen from above: metres along the line, metres to its right (left is negative) and how far off it is.
    ///  Beyond the ends, Along stays at the end and Away grows.
    /// </summary>
    public (float Along, float Side, float Away) Locate(Vector3 p)
    {
        (float, float, float) best = (0f, 0f, float.MaxValue);
        for (int i = 0; i + 1 < Points.Length; i++)
        {
            float length = Along[i + 1] - Along[i];
            float dx = (Points[i + 1].X - Points[i].X) / length, dz = (Points[i + 1].Z - Points[i].Z) / length;
            float px = p.X - Points[i].X, pz = p.Z - Points[i].Z;
            float t = Math.Clamp(px * dx + pz * dz, 0f, length);
            float ox = px - dx * t, oz = pz - dz * t, away = MathF.Sqrt(ox * ox + oz * oz);
            if (away < best.Item3) best = (Along[i] + t, -px * dz + pz * dx, away);
        }
        return best;
    }

    /// <summary>
    ///  Fresh points on a smooth curve through the old ones: close together near the start, further apart with distance,
    ///  because far away nobody sees the difference.
    /// </summary>
    /// <param name="growth">Extra step per metre from the start.</param>
    public ArTrack Resample(float from, float reach, float step, float growth, int most)
    {
        if (Count < 2) return Empty;
        float end = MathF.Min(Length, from + reach);
        var points = new List<Vector3>(most);
        var values = Values.Length > 0 ? new List<float>(most) : null;
        for (float s = MathF.Max(from, 0f); points.Count < most; s += step + (s - from) * growth)
        {
            bool last = s >= end;
            if (last) s = end;
            points.Add(Curve(s));
            values?.Add(ValueAt(s));
            if (last) break;
        }
        return new ArTrack(points, values);
    }

    // Passes through every point; the direction at a point is that from the one before it to the one after it.
    private Vector3 Curve(float s)
    {
        int i = Piece(s);
        float length = Along[i + 1] - Along[i], t = Math.Clamp((s - Along[i]) / length, 0f, 1f);
        Vector3 a = Slope(i) * length, b = Slope(i + 1) * length;
        float t2 = t * t, t3 = t2 * t;
        return Points[i] * (2f * t3 - 3f * t2 + 1f) + a * (t3 - 2f * t2 + t) + Points[i + 1] * (3f * t2 - 2f * t3) + b * (t3 - t2);
    }

    private Vector3 Slope(int i)
    {
        int a = Math.Max(i - 1, 0), b = Math.Min(i + 1, Points.Length - 1);
        return (Points[b] - Points[a]) / (Along[b] - Along[a]);
    }

    /// <summary>To the right at every point, a little longer in corners so that a ribbon keeps its width there.</summary>
    public Vector3[] Rights()
    {
        var rights = new Vector3[Points.Length];
        for (int i = 0; i < Points.Length; i++)
        {
            Vector3 before = Ahead(Math.Max(i - 1, 0)), after = Ahead(Math.Min(i, Points.Length - 2));
            Vector3 sum = before + after;
            if (sum.LengthSquared() < 0.01f) sum = after; // it turns right back
            Vector3 f = Vector3.Normalize(sum);
            float widen = 1f / Math.Clamp(Vector3.Dot(f, after), 0.7f, 1f);
            rights[i] = new Vector3(-f.Z, 0f, f.X) * widen;
        }
        return rights;
    }

    private Vector3 Ahead(int i)
    {
        if (Points.Length < 2) return Vector3.UnitX;
        i = Math.Clamp(i, 0, Points.Length - 2);
        return Vector3.Normalize((Points[i + 1] - Points[i]) with { Y = 0f });
    }

    /// <summary>
    ///  Glides from the line shown until now towards a new one instead of jumping: each new point keeps part of its sideways
    ///  distance to the old line. Too far apart (another route) it does jump.
    /// </summary>
    /// <param name="keep">1: stays on the old line, 0: straight to the new one.</param>
    public Vector3[] Ease(ArTrack shown, float keep, float snap)
    {
        if (shown.Count < 2 || Count < 2 || keep <= 0f) return Points;
        var rights = Rights();
        var eased = new Vector3[Count];
        float side = 0f, rise = 0f;
        for (int i = 0; i < Count; i++)
        {
            var (s, d, away) = shown.Locate(Points[i]);
            if (away > snap) return Points;
            // Past the old line's end, carry on with the last offset, fading out.
            if (s < shown.Length - 0.01f) (side, rise) = (d, shown.At(s).At.Y - Points[i].Y);
            else (side, rise) = (side * 0.8f, rise * 0.8f);
            eased[i] = Points[i] + (new Vector3(0f, rise, 0f) - Vector3.Normalize(rights[i]) * side) * keep;
        }
        return eased;
    }
}

/// <summary>Small sums for the drawing.</summary>
public static class ArMath
{
    /// <summary>0 at from, 1 at to, smooth in between and held outside. From may be the larger one.</summary>
    public static float Smooth(float from, float to, float x)
    {
        if (from == to) return x < from ? 0f : 1f;
        float t = Math.Clamp((x - from) / (to - from), 0f, 1f);
        return t * t * (3f - 2f * t);
    }

    /// <summary>How much of the old to keep after dt seconds when it should settle in about settle seconds.</summary>
    public static float Keep(float dt, float settle) => settle <= 0f ? 0f : MathF.Exp(-MathF.Max(dt, 0f) * 3f / settle);

    /// <summary>Fewer points for the same line: leaves out what lies within tolerance (m) of the straight between its neighbours.</summary>
    public static Vector3[] Simplify(Vector3[] line, float tolerance)
    {
        if (line.Length < 3) return line;
        var keep = new bool[line.Length];
        keep[0] = keep[^1] = true;
        var todo = new Stack<(int, int)>();
        todo.Push((0, line.Length - 1));
        while (todo.Count > 0)
        {
            var (a, b) = todo.Pop();
            Vector3 along = line[b] - line[a];
            float square = along.LengthSquared(), worst = tolerance;
            int at = -1;
            for (int i = a + 1; i < b; i++)
            {
                Vector3 d = line[i] - line[a];
                float t = square < 1e-6f ? 0f : Math.Clamp(Vector3.Dot(d, along) / square, 0f, 1f);
                float off = (d - along * t).Length();
                if (off > worst) (worst, at) = (off, i);
            }
            if (at < 0) continue;
            keep[at] = true;
            todo.Push((a, at));
            todo.Push((at, b));
        }
        var left = new List<Vector3>();
        for (int i = 0; i < line.Length; i++) if (keep[i]) left.Add(line[i]);
        return left.ToArray();
    }

    /// <summary>
    ///  Where the plan comes to a stand (m along), null when it does not. A plan that starts from standing counts from where
    ///  it gets going; one that never gets going stops nowhere in particular.
    /// </summary>
    public static float? StopAt(ArTrack plan)
    {
        bool going = false;
        for (int i = 0; i < plan.Values.Length; i++)
        {
            if (plan.Values[i] > 0.8f) going = true;
            else if (going && plan.Values[i] < 0.3f) return plan.Along[i];
        }
        return null;
    }

    /// <summary>The plan wants the truck to stand where it is.</summary>
    public static bool Standing(ArTrack plan) => plan.Values.Length > 0 && plan.Values.All(v => v < 0.8f);

    /// <summary>0 to 1 at a point of the plan: how clearly it brakes there. Lifting off (under 0.25 m/s²) is not braking.</summary>
    public static float Slowing(ArTrack plan, float s)
    {
        if (plan.Values.Length < 2) return 0f;
        float a = MathF.Max(s - 4f, 0f), b = MathF.Min(s + 4f, plan.Length);
        if (b - a < 0.5f) return 0f;
        float before = plan.ValueAt(a), after = plan.ValueAt(b);
        return Smooth(0.25f, 1.0f, (before * before - after * after) / (2f * (b - a)));
    }

    /// <summary>The highlight of a turning beam: 1 at the beam, fading over the part of the circle it just passed.</summary>
    public static float Sweep(float beam, float angle, float tail = 1.4f)
    {
        float behind = (beam - angle) % MathF.Tau;
        if (behind < 0f) behind += MathF.Tau;
        return behind >= tail ? 0f : (1f - behind / tail) * (1f - behind / tail);
    }

    /// <summary>Room beside the truck, as a number to read at a glance. The sensors look 3 m far.</summary>
    public static string GapText(float metres) =>
        !float.IsFinite(metres) ? "?"
        : metres >= 2.95f ? "3 m+"
        : metres >= 0.995f ? metres.ToString("0.0", CultureInfo.InvariantCulture) + " m"
        : (MathF.Round(metres * 100f) + 0f).ToString("0", CultureInfo.InvariantCulture) + " cm"; // + 0: or it says "-0 cm"

    public static string DistanceText(float metres) =>
        !float.IsFinite(metres) ? ""
        : metres >= 995f ? (metres / 1000f).ToString("0.0", CultureInfo.InvariantCulture) + " km"
        : metres >= 100f ? (MathF.Round(metres / 10f) * 10f).ToString("0", CultureInfo.InvariantCulture) + " m"
        : MathF.Round(MathF.Max(metres, 0f)).ToString("0", CultureInfo.InvariantCulture) + " m";
}

/// <summary>Shows something softly: it comes in and goes out over a moment, and while going out the last one stays up.</summary>
public sealed class ArFader<T> where T : class
{
    public T? Shown { get; private set; }
    /// <summary>0 gone, 1 fully there.</summary>
    public float Level { get; private set; }

    public void Step(T? now, float dt, float rise = 0.3f, float fall = 0.45f)
    {
        if (now != null) Shown = now;
        Level = Math.Clamp(Level + (now != null ? dt / rise : -dt / fall), 0f, 1f);
        if (Level <= 0f && now == null) Shown = null;
    }
}

/// <summary>A box standing on the ground: a vehicle, a trailer. Lo and Hi are world heights.</summary>
public readonly record struct ArSolid(Box Box, float Lo, float Hi)
{
    public Vector3 Corner(int i, bool top)
    {
        // 0 front left, 1 front right, 2 rear right, 3 rear left
        Vector2 p = Box.Centre + Box.Forward * (i < 2 ? Box.HalfLength : -Box.HalfLength)
                               + Box.Right * (i is 1 or 2 ? Box.HalfWidth : -Box.HalfWidth);
        return new Vector3(p.X, top ? Hi : Lo, p.Y);
    }

    public ArSolid Moved(Vector3 by) => new(Box with { Centre = Box.Centre + new Vector2(by.X, by.Z) }, Lo + by.Y, Hi + by.Y);

    public ArSolid Grown(float by) => new(Box with { HalfLength = Box.HalfLength + by, HalfWidth = Box.HalfWidth + by }, Lo, Hi + by);

    public bool Holds(Vector3 p)
    {
        var d = new Vector2(p.X - Box.Centre.X, p.Z - Box.Centre.Y);
        return p.Y >= Lo && p.Y <= Hi && MathF.Abs(Vector2.Dot(d, Box.Forward)) <= Box.HalfLength && MathF.Abs(Vector2.Dot(d, Box.Right)) <= Box.HalfWidth;
    }
}

/// <summary>A box as seen from one fixed eye, worked out once: asked for a thousand points in every frame.</summary>
public readonly struct ArShade
{
    private readonly Vector2 forward, right, eye;
    private readonly Vector3 at;
    private readonly float halfLength, halfWidth, lo, hi;

    public ArShade(in ArSolid solid, Vector3 from)
    {
        (forward, right, at) = (solid.Box.Forward, solid.Box.Right, from);
        (halfLength, halfWidth, lo, hi) = (solid.Box.HalfLength, solid.Box.HalfWidth, solid.Lo - from.Y, solid.Hi - from.Y);
        Vector2 d = new Vector2(from.X, from.Z) - solid.Box.Centre;
        eye = new Vector2(Vector2.Dot(d, forward), Vector2.Dot(d, right));
    }

    /// <summary>Is the box in the way between the eye and a point?</summary>
    public bool Hides(Vector3 point)
    {
        Vector3 d = point - at;
        float t0 = 0f, t1 = 1f;
        return Slab(d.Y, lo, hi, ref t0, ref t1)
               && Slab(d.X * forward.X + d.Z * forward.Y, -halfLength - eye.X, halfLength - eye.X, ref t0, ref t1)
               && Slab(d.X * right.X + d.Z * right.Y, -halfWidth - eye.Y, halfWidth - eye.Y, ref t0, ref t1)
               && t0 > 0f;
    }

    private static bool Slab(float step, float lo, float hi, ref float t0, ref float t1)
    {
        if (MathF.Abs(step) < 1e-6f) return lo <= 0f && hi >= 0f;
        float by = 1f / step, a = lo * by, b = hi * by;
        if (a > b) (a, b) = (b, a);
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
        return t0 <= t1;
    }
}

/// <summary>
///  The camera. Turns a point into (x, y, w): pixels times depth, and the depth itself in metres. Dividing comes last, after
///  cutting off what is behind the camera: ETS2LA's own Draw3D calls drop a whole line as soon as one end is behind it.
/// </summary>
public readonly struct ArEye
{
    /// <summary>Nothing nearer than this is drawn (m).</summary>
    public const float Near = 0.6f;

    private readonly Matrix4x4 all;
    public readonly float Width, Height;
    /// <summary>Pixels a metre covers at 1 m distance.</summary>
    public readonly float Scale;
    /// <summary>Where the camera is, in the same coordinates as the points.</summary>
    public readonly Vector3 Position;

    /// <param name="origin">Where the drawing's 0,0,0 lies in the coordinates of the view matrix.</param>
    public ArEye(Matrix4x4 view, Matrix4x4 projection, Vector3 origin, float width, float height)
    {
        (Width, Height) = (width, height);
        Matrix4x4 clip = Matrix4x4.CreateTranslation(origin) * view * projection;
        Scale = 0.5f * height * new Vector3(clip.M12, clip.M22, clip.M32).Length();
        // From -1..1 (y up) to pixels (y down), still multiplied by w.
        all = clip * new Matrix4x4(0.5f * width, 0f, 0f, 0f,
                                   0f, -0.5f * height, 0f, 0f,
                                   0f, 0f, 1f, 0f,
                                   0.5f * width, 0.5f * height, 0f, 1f);
        Position = Matrix4x4.Invert(view, out var back) ? back.Translation - origin : Vector3.Zero;
    }

    public Vector3 Project(Vector3 p)
    {
        Vector4 c = Vector4.Transform(p, all);
        return new Vector3(c.X, c.Y, c.W);
    }

    /// <summary>On the screen, or null when behind the camera (or too close to it).</summary>
    public Vector2? Screen(Vector3 p)
    {
        Vector3 h = Project(p);
        return h.Z >= Near && !Broken(h) ? new Vector2(h.X, h.Y) / h.Z : null;
    }

    /// <summary>A projected point that is no number, or so far off that it cannot be meant.</summary>
    public static bool Broken(Vector3 projected) => !(MathF.Abs(projected.X) + MathF.Abs(projected.Y) + MathF.Abs(projected.Z) < 1e7f);

    /// <summary>Where a line from a point in front of the camera to one behind it leaves the picture: part of the way from a to b.</summary>
    public static float Cut(Vector3 a, Vector3 b) => Math.Clamp((a.Z - Near) / (a.Z - b.Z), 0f, 1f);
}

/// <summary>A vehicle or a trailer on the road, as the drawing needs it.</summary>
/// <param name="Id">The game's number for the vehicle; its trailers carry the same.</param>
/// <param name="Part">0 the vehicle itself, 1 and up its trailers.</param>
/// <param name="Turn">How fast it turns, radians per second, positive to the left.</param>
public readonly record struct ArMover(int Id, int Part, ArSolid Solid, Vector3 Velocity, float Turn)
{
    public Vector3 At => new(Solid.Box.Centre.X, Solid.Lo, Solid.Box.Centre.Y);

    /// <summary>Where its nose will be over the next seconds if it goes on as it does now.</summary>
    public Vector3[] Ahead(float seconds, int steps)
    {
        var path = new Vector3[steps + 1];
        var going = new Vector2(Velocity.X, Velocity.Z);
        Vector2 at = Solid.Box.Centre + (going.LengthSquared() > 0.01f ? Vector2.Normalize(going) * Solid.Box.HalfLength : Vector2.Zero);
        float dt = seconds / steps, y = Solid.Lo;
        path[0] = new Vector3(at.X, y, at.Y);
        // Left is counterclockwise seen from above, with x east and z south.
        float cos = MathF.Cos(Turn * dt), sin = MathF.Sin(Turn * dt);
        for (int i = 1; i <= steps; i++)
        {
            at += going * dt;
            y += Velocity.Y * dt;
            path[i] = new Vector3(at.X, y, at.Y);
            going = new Vector2(going.X * cos + going.Y * sin, going.Y * cos - going.X * sin);
        }
        return path;
    }
}

/// <summary>Why a vehicle is worth a frame around it.</summary>
public enum ArRole { None, Lead, Crossing, Closing }

/// <summary>Remembers which way each vehicle goes. The game tells the speed and the box, but not which end is the front.</summary>
public sealed class ArMotion
{
    private sealed class Seen { public Vector2 At, Going, Facing; public double Time, TurnTime; public float Turn; }
    private readonly Dictionary<int, Seen> seen = new();

    /// <param name="axis">Along the vehicle, either way round.</param>
    /// <param name="number">Tells the parts of all vehicles apart.</param>
    public (Vector2 Forward, float Turn) Step(int number, Vector2 at, Vector2 axis, float speed, double time)
    {
        axis = axis.LengthSquared() > 1e-6f ? Vector2.Normalize(axis) : Vector2.UnitX;
        if (!seen.TryGetValue(number, out var s) || time - s.Time > 2.0 || time < s.Time || Vector2.Distance(at, s.At) > 80f)
        {
            // New, or the number now belongs to another vehicle.
            seen[number] = new Seen { At = at, Time = time, TurnTime = time, Facing = axis };
            return (axis, 0f);
        }
        Vector2 moved = at - s.At;
        if (moved.Length() > 0.4f) (s.Going, s.At) = (Vector2.Normalize(moved), at);
        s.Time = time;

        // Reversing out of a parking bay is rare: take the way it goes for its front.
        Vector2 hint = s.Going != Vector2.Zero ? s.Going : s.Facing;
        if (Vector2.Dot(axis, hint) < 0f) axis = -axis;

        double dt = time - s.TurnTime;
        if (dt >= 0.08)
        {
            float cross = s.Facing.X * axis.Y - s.Facing.Y * axis.X; // positive: to the right (z points south)
            float turn = Vector2.Dot(s.Facing, axis) < 0f ? 0f : -MathF.Asin(Math.Clamp(cross, -1f, 1f)) / (float)dt;
            s.Turn += (Math.Clamp(turn, -1f, 1f) - s.Turn) * 0.35f;
            (s.Facing, s.TurnTime) = (axis, time);
        }
        return (axis, MathF.Abs(speed) < 1f || MathF.Abs(s.Turn) < 0.02f ? 0f : s.Turn);
    }

    public void Forget(double before)
    {
        foreach (var (id, s) in seen) if (s.Time < before) seen.Remove(id);
    }
}

/// <summary>Which vehicles matter for the way ahead.</summary>
public static class ArJudge
{
    /// <param name="path">Where the truck means to go, from its front.</param>
    /// <returns>Its role, metres along the path to it (or to where it will cross) and seconds until it gets tight.</returns>
    public static (ArRole Role, float Along, float Seconds) Role(in ArMover m, ArTrack path, float speed, float halfWidth = 1.3f)
    {
        var none = (ArRole.None, 0f, float.MaxValue);
        if (path.Count < 2) return none;
        var (s, _, away) = path.Locate(m.At);
        Vector3 f3 = path.At(s).Forward;
        var f = new Vector2(f3.X, f3.Z);
        var v = new Vector2(m.Velocity.X, m.Velocity.Z);
        Box b = m.Solid.Box;
        // How far the box reaches along and across the path, however it stands on it.
        float along = MathF.Abs(Vector2.Dot(b.Forward, f)) * b.HalfLength + MathF.Abs(Vector2.Dot(b.Right, f)) * b.HalfWidth;
        float across = MathF.Abs(Vector2.Dot(b.Right, f)) * b.HalfLength + MathF.Abs(Vector2.Dot(b.Forward, f)) * b.HalfWidth;
        if (MathF.Abs(m.Solid.Lo - path.At(s).At.Y) > 4f) return none; // on a bridge, or under it

        float with = Vector2.Dot(v, f), near = s - along;
        if (s > 0f && s < path.Length && away < across + halfWidth - 0.25f)
        {
            float closing = MathF.Max(speed, 0f) - with, t = closing > 0.5f ? MathF.Max(near, 0f) / closing : float.MaxValue;
            return (t < 6f && closing > 2f ? ArRole.Closing : ArRole.Lead, MathF.Max(near, 0f), t);
        }

        // Not on it now: will it be, coming from the side?
        float pace = v.Length();
        if (pace < 1.5f || MathF.Abs(with) > pace * 0.87f) return none;
        Vector3[] ahead = m.Ahead(4f, 16);
        for (int i = 0; i < ahead.Length; i++)
        {
            var (at, _, off) = path.Locate(ahead[i]);
            if (off < halfWidth + b.HalfWidth && at > 0f && at < MathF.Min(path.Length, 80f)) return (ArRole.Crossing, at, i * 0.25f);
        }
        return none;
    }
}
