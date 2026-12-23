using System.Diagnostics;
using System.Numerics;
using BlindSpotBeeper;
using ETS2LA.Backend.Events;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Overlay;
using ETS2LA.Overlay.AR;
using ETS2LA.Shared;
using FsdAwareness;
using Hexa.NET.ImGui;

namespace Autonomy;

/// <summary>A corner of a triangle on the screen (pixels) with its colour as ImGui packs it.</summary>
public readonly record struct ArVertex(Vector2 At, uint Colour);

/// <summary>All the drawing needs from the screen, so that a test or a preview can stand in for the game.</summary>
public interface IArCanvas
{
    void Triangles(ReadOnlySpan<ArVertex> vertices, ReadOnlySpan<ushort> indices);
    Vector2 TextSize(string text, float pixels, bool bold);
    void Text(Vector2 at, string text, float pixels, bool bold, uint colour);
}

/// <summary>
///  Draws lines, surfaces and text of the world on a canvas. Cuts everything off cleanly at the camera, gives lines soft edges
///  (the overlay has no smoothing of its own for these) and collects triangles, so the canvas is called only a few times a frame.
/// </summary>
public sealed class ArBrush
{
    private readonly ArVertex[] vertices = new ArVertex[16000];
    private readonly ushort[] indices = new ushort[60000];
    private int nv, ni;

    // The line being put together, on the screen.
    private Vector2[] at = new Vector2[256];
    private float[] half = new float[256];
    private ArInk[] ink = new ArInk[256];
    private int count;

    private Vector3[] seen = new Vector3[512];
    private int[] number = new int[512];

    private IArCanvas canvas = null!;
    public ArEye Eye { get; private set; }

    /// <summary>Things on the ground come in between these distances from the camera (m), so that they do not lie on the dashboard.</summary>
    public (float From, float To) NearFade { get; set; }
    /// <summary>And go out between these.</summary>
    public (float From, float To) FarFade { get; set; }
    /// <summary>Everything is dimmed by this: for parts that come and go.</summary>
    public float Level { get; set; } = 1f;

    /// <summary>What to hide behind. The overlay knows no depth: without this, the road ahead is painted over the own trailer.</summary>
    public enum Cover { None, Own, All }
    public Cover Behind { get; set; }
    private readonly ArShade[] cover = new ArShade[32];
    private int own, covers;

    /// <param name="rig">The own truck and trailers; a unit the camera sits in hides nothing.</param>
    public void Hide(ArSolid[] rig, ArSolid[] others)
    {
        own = covers = 0;
        foreach (var r in rig) if (own < 8 && !r.Grown(0.6f).Holds(Eye.Position)) cover[own++] = new ArShade(r, Eye.Position);
        covers = own;
        foreach (var o in others) if (covers < cover.Length && !o.Holds(Eye.Position)) cover[covers++] = new ArShade(o, Eye.Position);
    }

    private float Veil(Vector3 p)
    {
        int n = Behind == Cover.None ? 0 : Behind == Cover.Own ? own : covers;
        for (int i = 0; i < n; i++) if (cover[i].Hides(p)) return 0.05f;
        return 1f;
    }

    public void Begin(IArCanvas to, in ArEye eye)
    {
        (canvas, Eye, nv, ni, count, Level) = (to, eye, 0, 0, 0, 1f);
        (Behind, own, covers) = (Cover.None, 0, 0);
        NearFade = (0f, 0f);
        FarFade = (1e6f, 1e6f);
    }

    public void Flush()
    {
        if (ni > 0) canvas.Triangles(vertices.AsSpan(0, nv), indices.AsSpan(0, ni));
        nv = ni = 0;
    }

    private void Room(int v, int i)
    {
        if (nv + v > vertices.Length || ni + i > indices.Length) Flush();
    }

    private float Fade(float depth) =>
        Level * (depth < NearFade.To ? ArMath.Smooth(NearFade.From, NearFade.To, depth) : 1f)
              * (depth > FarFade.From ? 1f - ArMath.Smooth(FarFade.From, FarFade.To, depth) : 1f);

    private ushort Add(Vector2 p, ArInk c)
    {
        vertices[nv] = new ArVertex(p, c.Packed);
        return (ushort)nv++;
    }

    private void Triangle(int a, int b, int c)
    {
        indices[ni++] = (ushort)a;
        indices[ni++] = (ushort)b;
        indices[ni++] = (ushort)c;
    }

    // ---- surfaces ----

    /// <summary>Triangles in the world, each corner with its own colour.</summary>
    public void Mesh(ReadOnlySpan<Vector3> points, ReadOnlySpan<ArInk> inks, ReadOnlySpan<ushort> corners)
    {
        if (points.Length > seen.Length)
        {
            seen = new Vector3[points.Length * 2];
            number = new int[points.Length * 2];
        }
        Room(points.Length + corners.Length, corners.Length * 2);
        if (nv + points.Length + corners.Length > vertices.Length || ni + corners.Length * 2 > indices.Length) return; // absurdly large
        for (int i = 0; i < points.Length; i++)
        {
            seen[i] = Eye.Project(points[i]);
            number[i] = -1;
        }
        Span<int> at = stackalloc int[4];
        for (int t = 0; t + 2 < corners.Length; t += 3)
        {
            int n = 0;
            if (ArEye.Broken(seen[corners[t]]) || ArEye.Broken(seen[corners[t + 1]]) || ArEye.Broken(seen[corners[t + 2]])) continue;
            for (int k = 0; k < 3; k++)
            {
                int a = corners[t + k], b = corners[t + (k + 1) % 3];
                Vector3 p = seen[a], q = seen[b];
                bool front = p.Z >= ArEye.Near, next = q.Z >= ArEye.Near;
                if (front)
                {
                    if (number[a] < 0) number[a] = Add(new Vector2(p.X, p.Y) / p.Z, inks[a].Dim(Fade(p.Z) * Veil(points[a])));
                    at[n++] = number[a];
                }
                if (front != next)
                {
                    float cut = ArEye.Cut(p, q);
                    Vector3 m = Vector3.Lerp(p, q, cut);
                    at[n++] = Add(new Vector2(m.X, m.Y) / m.Z, ArInk.Mix(inks[a], inks[b], cut).Dim(Fade(m.Z)));
                }
            }
            for (int k = 2; k < n; k++) Triangle(at[0], at[k - 1], at[k]);
        }
    }

    public void Quad(Vector3 a, Vector3 b, Vector3 c, Vector3 d, ArInk ia, ArInk ib, ArInk ic, ArInk id)
    {
        Span<Vector3> p = stackalloc Vector3[] { a, b, c, d };
        Span<ArInk> i = stackalloc ArInk[] { ia, ib, ic, id };
        ReadOnlySpan<ushort> corners = stackalloc ushort[] { 0, 1, 2, 0, 2, 3 };
        Mesh(p, i, corners);
    }

    // ---- lines ----

    /// <summary>
    ///  A line through the world that is so many metres wide, but never thinner or wider on the screen than given (pixels).
    ///  Where it would be thinner it gets paler instead.
    /// </summary>
    /// <param name="inks">One per point, or a single one.</param>
    /// <param name="glow">Fades from the middle to the edge instead of being solid.</param>
    public void Stroke(ReadOnlySpan<Vector3> points, ReadOnlySpan<ArInk> inks, float metres, float least, float most, bool closed = false, bool glow = false)
    {
        int n = points.Length, total = closed ? n + 1 : n;
        if (n < 2 || inks.Length == 0) return;
        if (at.Length < total + 2)
        {
            at = new Vector2[total * 2];
            half = new float[total * 2];
            ink = new ArInk[total * 2];
        }
        count = 0;
        Vector3 before = default;
        ArInk last = default;
        bool whole = closed;
        for (int i = 0; i < total; i++)
        {
            Vector3 h = Eye.Project(points[i % n]);
            if (ArEye.Broken(h))
            {
                // Go on after it as if a new line began there.
                Run(false, glow);
                (whole, before) = (false, default);
                continue;
            }
            ArInk c = inks.Length < n ? inks[0] : inks[i % n];
            if (Behind != Cover.None) c = c.Dim(Veil(points[i % n]));
            bool front = h.Z >= ArEye.Near, was = before.Z >= ArEye.Near;
            if (i > 0 && front != was && before != default)
            {
                float cut = ArEye.Cut(before, h);
                if (!was) count = 0;
                Put(Vector3.Lerp(before, h, cut), ArInk.Mix(last, c, cut), metres, least, most);
                if (was) Run(false, glow);
            }
            if (front) Put(h, c, metres, least, most);
            else whole = false;
            (before, last) = (h, c);
        }
        Run(whole, glow);
    }

    /// <summary>A straight line from a to b.</summary>
    public void Line(Vector3 a, Vector3 b, ArInk ia, ArInk ib, float metres, float least, float most, bool glow = false)
    {
        Span<Vector3> p = stackalloc Vector3[] { a, b };
        Span<ArInk> i = stackalloc ArInk[] { ia, ib };
        Stroke(p, i, metres, least, most, false, glow);
    }

    private void Put(Vector3 h, ArInk c, float metres, float least, float most)
    {
        float wide = metres * Eye.Scale / h.Z;
        c = c.Dim(Fade(h.Z) * (wide < least ? MathF.Max(wide / least, 0.35f) : 1f));
        Put(new Vector2(h.X, h.Y) / h.Z, Math.Clamp(wide, least, most) / 2f, c);
    }

    private void Put(Vector2 p, float halfWidth, ArInk c)
    {
        if (count > 0 && Vector2.DistanceSquared(at[count - 1], p) < 0.04f) return;
        (at[count], half[count], ink[count]) = (p, halfWidth, c);
        count++;
    }

    // Turns the collected points into a band with soft edges.
    private void Run(bool closed, bool glow)
    {
        int n = count;
        count = 0;
        if (n < 2) return;
        Vector2 lo = at[0], hi = at[0];
        float solid = 0f;
        for (int i = 0; i < n; i++)
        {
            (lo, hi) = (Vector2.Min(lo, at[i]), Vector2.Max(hi, at[i]));
            solid = MathF.Max(solid, ink[i].A);
        }
        if (solid < 0.004f || hi.X < -50f || hi.Y < -50f || lo.X > Eye.Width + 50f || lo.Y > Eye.Height + 50f) return;
        Room(n * 4, n * 18);
        if (n * 4 > vertices.Length || n * 18 > indices.Length) return;

        for (int i = 0; i < n; i++)
        {
            int p = i > 0 ? i - 1 : closed ? n - 2 : 0, q = i < n - 1 ? i + 1 : closed ? 1 : n - 1;
            Vector2 a = i == p ? at[q] - at[i] : at[i] - at[p], b = i == q ? a : at[q] - at[i];
            b = Vector2.Normalize(b);
            var side = new Vector2(-b.Y, b.X);
            if (p != i && q != i)
            {
                // A joint: half way between the two directions, longer in sharp corners.
                Vector2 way = Vector2.Normalize(a) + b;
                way = way.LengthSquared() < 0.05f ? b : Vector2.Normalize(way);
                side = new Vector2(-way.Y, way.X) / Math.Clamp(Vector2.Dot(way, b), 0.5f, 1f);
            }
            float w = half[i], outer = glow ? w : w + 0.6f, inner = glow ? 0f : MathF.Max(w - 0.6f, 0f);
            ArInk none = ink[i] with { A = 0f };
            Add(at[i] - side * outer, none);
            Add(at[i] - side * inner, ink[i]);
            Add(at[i] + side * inner, ink[i]);
            Add(at[i] + side * outer, none);
            if (i == 0) continue;
            for (int k = 0; k < 3; k++)
            {
                if (glow && k == 1) continue; // nothing between: both inner edges lie on the middle
                int u = nv - 8 + k, v = nv - 4 + k;
                Triangle(u, u + 1, v + 1);
                Triangle(u, v + 1, v);
            }
        }
    }

    // ---- on the screen ----

    /// <summary>Part of a circle on the screen, from the top clockwise.</summary>
    public void Arc(Vector2 centre, float radius, float from, float to, float wide, ArInk c)
    {
        int steps = Math.Clamp((int)(MathF.Abs(to - from) * 6f), 2, 48);
        count = 0;
        for (int i = 0; i <= steps; i++)
        {
            float a = from + (to - from) * i / steps;
            Put(centre + new Vector2(MathF.Sin(a), -MathF.Cos(a)) * radius, wide / 2f, c.Dim(Level));
        }
        Run(MathF.Abs(to - from) > 6.28f, false);
    }

    /// <summary>A panel with round corners.</summary>
    public void Panel(Vector2 from, Vector2 to, float round, ArInk c)
    {
        const int Steps = 6;
        c = c.Dim(Level);
        round = MathF.Min(round, MathF.Min(to.X - from.X, to.Y - from.Y) / 2f);
        Room(8 * (Steps + 1) + 1, 4 * (Steps + 1) * 9);
        int middle = Add((from + to) / 2f, c), first = nv, n = 4 * (Steps + 1);
        for (int k = 0; k < 4; k++)
        {
            var centre = new Vector2(k is 0 or 3 ? to.X - round : from.X + round, k < 2 ? to.Y - round : from.Y + round);
            for (int i = 0; i <= Steps; i++)
            {
                float a = (k + (float)i / Steps) * MathF.PI / 2f;
                var way = new Vector2(MathF.Cos(a), MathF.Sin(a));
                Add(centre + way * MathF.Max(round - 0.5f, 0f), c);
                Add(centre + way * (round + 0.6f), c with { A = 0f });
            }
        }
        for (int i = 0; i < n; i++)
        {
            int a = first + i * 2, b = first + (i + 1) % n * 2;
            Triangle(middle, a, b);
            Triangle(a, a + 1, b + 1);
            Triangle(a, b + 1, b);
        }
    }

    /// <summary>A small solid triangle on the screen.</summary>
    public void Tip(Vector2 a, Vector2 b, Vector2 c, ArInk colour)
    {
        Room(3, 3);
        colour = colour.Dim(Level);
        Triangle(Add(a, colour), Add(b, colour), Add(c, colour));
    }

    public Vector2 Measure(string text, float pixels, bool bold) => canvas.TextSize(text, pixels, bold);

    public void Text(Vector2 where, string text, float pixels, bool bold, ArInk c)
    {
        Flush(); // so that it lies on top of what came before
        canvas.Text(where, text, pixels, bold, c.Dim(Level).Packed);
    }
}

/// <summary>What the drawing is made from, taken together at one moment. World coordinates.</summary>
public sealed record ArInput
{
    public double Time { get; init; }
    /// <summary>Null when the autonomy part is off or has gone quiet.</summary>
    public View? View { get; init; }
    /// <summary>The truck (first) and its trailers. Nothing is drawn without a truck.</summary>
    public ArSolid[] Rig { get; init; } = Array.Empty<ArSolid>();
    public float Speed { get; init; }
    public ArMover[] Movers { get; init; } = Array.Empty<ArMover>();
    /// <summary>ETS2LA's route, the map lane, the game's GPS and the toll guide's line.</summary>
    public Vector3[] Route { get; init; } = Array.Empty<Vector3>();
    public Vector3[] Lane { get; init; } = Array.Empty<Vector3>();
    public Vector3[] Gps { get; init; } = Array.Empty<Vector3>();
    public Vector3[] Guide { get; init; } = Array.Empty<Vector3>();
    public bool Steering { get; init; }
    /// <summary>ETS2LA's own limit for how far AR is drawn (m).</summary>
    public float Reach { get; init; } = 150f;
}

/// <summary>
///  The picture itself, without the game. Build prepares everything heavy (any thread, one at a time); Paint puts the last
///  prepared picture on a canvas (the overlay's thread).
/// </summary>
public sealed class ArPicture
{
    private const float HalfWidth = 1.25f;    // the ribbon is as wide as the truck
    private const float Lift = 0.05f;         // above the road, as paint would be
    private const float Tall = 3.9f;          // a lorry
    private const float Pattern = 16f;        // the light and the arrows on the ribbon repeat after this many metres
    private const float Dash = 3f;            // so do the dashes of a dashed line
    private const float Open = 100f;          // seeing this far at a crossing is far enough
    private const int MostHits = 360, MostMovers = 6;

    // ---- what Build hands to Paint; never changed afterwards, relative to Anchor ----

    private sealed record Ribbon(Vector3[] Points, ArInk[] Inks, ushort[] Corners, float[] Along, Vector3[] Left, Vector3[] Right,
                                 ArInk[] Rails, ArTrack Middle, float Flow, bool Shut);
    private readonly record struct Hit(ArInk Ink, float Angle, bool Vehicle, bool Linked);
    private sealed record Gap(ArSolid[] Ghost, int Tight, ArInk Ink, ArInk Pale, Vector3[] Caliper, ArInk LeftInk, ArInk RightInk, string Left, string Right, Vector3 Label);
    private sealed record Corridor(Vector3[] Left, Vector3[] Right, ArInk[] LeftInks, ArInk[] RightInks);
    private sealed record Wall(Vector3 At, Vector3 Right, float Half);
    private sealed record Beacon(Vector3 At, Vector3 Forward, float Radius, string Label, string Distance);
    private sealed record Fans(Vector3 From, Vector3 Forward, Vector3 Right, float LeftSight, float RightSight, string LeftText, string RightText);
    private sealed record Banner(string Headline, string Why, float Sure, bool Unsure);
    private readonly record struct Marked(int Id, int Part, ArSolid Solid, ArInk Ink, Vector3[] Arrow, string Label);
    private readonly record struct Thin(Vector3[] Points, ArInk Ink, float Metres, bool Dashed, float Carry);

    private sealed record Frame
    {
        public double Time;
        public Vector3 Anchor;
        public float Speed, Reach;
        public ArPalette Palette = ArPalette.Normal;
        public ArSolid[] Rig = Array.Empty<ArSolid>();
        public (ArSolid Solid, Vector3 Velocity)[] Others = Array.Empty<(ArSolid, Vector3)>();
        public Ribbon? Ribbon; public float RibbonLevel;
        public Hit[] Hits = Array.Empty<Hit>();
        public Vector3[] Feet = Array.Empty<Vector3>(); // where each hit meets the ground
        public Corridor? Corridor; public float CorridorLevel;
        public Gap? Gap; public float GapLevel;
        public Wall? Wall; public float WallLevel;
        public Beacon? Beacon; public float BeaconLevel;
        public Fans? Fans; public float FansLevel;
        public Banner? Banner; public float BannerLevel;
        public Marked[] Marked = Array.Empty<Marked>();
        public Thin[] Thin = Array.Empty<Thin>();
    }

    private volatile Frame? frame;

    /// <summary>Set from anywhere; taken over with the next Build.</summary>
    public volatile ArDensity Density = ArDensity.Calm;
    public volatile bool ColourBlind;
    /// <summary>Arrows and light run along the ribbon, the beam turns, marks pulse. Off: everything lies still on the road.</summary>
    public volatile bool Moving;

    // ---- kept from one Build to the next ----

    private double lastTime = double.NaN;
    private ArTrack shown = ArTrack.Empty;                 // the ribbon as last drawn, in world coordinates
    private ArInk[] shownInks = Array.Empty<ArInk>();
    private ArTrack dashes = ArTrack.Empty;                // the dashed line of the last picture, and how far into a dash it began
    private float dashesAt;
    private float origin;                                  // how far along the world the ribbon starts: keeps the flow steady
    private readonly ArFader<Ribbon> ribbon = new();
    private readonly ArFader<Corridor> corridor = new();
    private readonly ArFader<Gap> gap = new();
    private readonly ArFader<Wall> wall = new();
    private readonly ArFader<Beacon> beacon = new();
    private readonly ArFader<Fans> fans = new();
    private readonly ArFader<Banner> banner = new();
    private Vector3 anchor;

    public void Clear() => frame = null;

    /// <summary>Prepares the picture for a moment.</summary>
    public void Build(ArInput input)
    {
        ArDensity density = Density;
        if (density == ArDensity.Off || input.Rig.Length == 0) { frame = null; lastTime = double.NaN; return; }
        // One broken number must not stay in what is carried from picture to picture.
        input = input with { Speed = float.IsFinite(input.Speed) ? input.Speed : 0f, Reach = float.IsFinite(input.Reach) ? input.Reach : 150f,
                             Movers = input.Movers.Where(m => Finite(m.At) && Finite(m.Velocity) && float.IsFinite(m.Turn)).ToArray() };
        bool full = density == ArDensity.Full;
        ArPalette palette = ColourBlind ? ArPalette.Safe : ArPalette.Normal;
        float dt = double.IsNaN(lastTime) ? 1f : Math.Clamp((float)(input.Time - lastTime), 0f, 1f);
        lastTime = input.Time;

        Box truck = input.Rig[0].Box;
        var middle = new Vector3(truck.Centre.X, input.Rig[0].Lo, truck.Centre.Y);
        var forward = new Vector3(truck.Forward.X, 0f, truck.Forward.Y);
        Vector3 front = middle + forward * truck.HalfLength;

        // Numbers near zero keep their precision on the graphics side; the anchor moves in steps so that faded-out parts stay put.
        if (Vector3.Distance(anchor, middle) > 200f)
        {
            anchor = new Vector3(MathF.Round(middle.X), MathF.Round(middle.Y), MathF.Round(middle.Z));
            // What is still fading out belongs to the old anchor. Rare (every 200 m): start those afresh.
            ribbon.Step(null, 10f); corridor.Step(null, 10f); gap.Step(null, 10f); wall.Step(null, 10f); beacon.Step(null, 10f); fans.Step(null, 10f);
            dt = 1f;
        }

        View? view = input.View;
        bool planned = view is { Path.Length: > 1 };
        ArTrack plan = planned ? new ArTrack(view!.Path, view.Speeds) : new ArTrack(input.Route);
        float from = 0f;
        if (plan.Count > 1)
        {
            var (s, _, away) = plan.Locate(front);
            if (away < 4f) from = s;
        }

        // ---- other vehicles: first, because the ribbon ends behind the one ahead ----

        float carAhead = float.MaxValue;
        var marked = new List<(Marked Mark, float Weight)>();
        ArTrack way = plan.Count > 1 ? plan.Resample(from, 110f, 2f, 0.02f, 48) : ArTrack.Empty;
        foreach (var m in input.Movers)
        {
            var (role, along, seconds) = ArJudge.Role(m, way, input.Speed);
            if (role == ArRole.None) continue;
            if (role != ArRole.Crossing) carAhead = MathF.Min(carAhead, along);
            if (!full) continue;
            ArInk ink = role switch
            {
                ArRole.Lead => palette.Car.Dim(0.85f),
                ArRole.Crossing => palette.Slow,
                _ => ArInk.Mix(palette.Stop, palette.Slow, ArMath.Smooth(2f, 5f, seconds)),
            };
            Vector3[] arrow = m.Part == 0 && m.Velocity.Length() > 0.8f ? Relative(m.Ahead(2f, 8), Lift) : Array.Empty<Vector3>();
            string label = role == ArRole.Lead && m.Part == 0 && along > 6f ? ArMath.DistanceText(along) : "";
            marked.Add((new Marked(m.Id, m.Part, m.Solid.Moved(-anchor), ink, arrow, label),
                        role == ArRole.Closing ? seconds : role == ArRole.Crossing ? 10f + seconds : 100f + along));
        }

        // ---- the ribbon ----

        Ribbon? now = null;
        if (plan.Count > 1 && from < plan.Length - 1f)
        {
            float reach = MathF.Min(MathF.Min(input.Reach, 140f), plan.Length - from);
            bool shut = false, car = false;
            float stop = float.MaxValue;
            if (ArMath.StopAt(plan) is { } s && s > from) stop = s - from;
            if (stop <= reach) (reach, shut) = (stop, true);
            if (carAhead - 0.5f < reach) (reach, shut, car) = (MathF.Max(carAhead - 0.5f, 0f), false, true);
            ArTrack fresh = plan.Resample(from, reach, 1f, 0.03f, 72);
            if (fresh.Count > 1 && reach > 1.5f)
                now = MakeRibbon(fresh, plan, from, stop, shut, car, view, planned, input, palette, dt);
        }
        if (now == null) (shown, shownInks) = (ArTrack.Empty, Array.Empty<ArInk>());
        ribbon.Step(now, dt);

        // ---- the tight spot ----

        Pinch? pinch = view?.Pinch;
        gap.Step(pinch != null ? MakeGap(pinch, view!, plan, forward, palette) : null, dt);
        corridor.Step(view is { Swept.Length: > 1 } && (full || pinch != null) ? MakeCorridor(view, pinch, plan, full, front, palette) : null, dt);
        wall.Step(view is { Blocked: true } ? MakeWall(pinch, plan, from, front, forward) : null, dt, 0.2f);

        // ---- the rest ----

        beacon.Step(view?.Spot is { } spot && Finite(spot.At)
            ? new Beacon(spot.At - anchor, Flat(spot.Forward), Math.Clamp(spot.Radius, 1.5f, 15f), spot.Label, ArMath.DistanceText(spot.Distance)) : null, dt, 0.5f);
        fans.Step(full && view?.Sight is { } sight
            ? MakeFans(sight.Left, sight.Right, plan, from, front, forward) : null, dt);
        bool unsure = view != null && view.Confidence < 0.8f;
        banner.Step(view != null && (unsure || view.Headline.Length > 0)
            ? new Banner(view.Headline.Length > 0 ? view.Headline : "Less sure of the way ahead", unsure ? view.ConfidenceWhy : "",
                         Math.Clamp(view.Confidence, 0f, 1f), unsure) : null, dt, 0.25f, 0.6f);

        var (hits, feet) = full && view != null ? MakeHits(view.Hits, middle, palette) : (Array.Empty<Hit>(), Array.Empty<Vector3>());
        frame = new Frame
        {
            Time = input.Time, Anchor = anchor, Speed = input.Speed, Reach = input.Reach, Palette = palette,
            Rig = input.Rig.Select(r => r.Moved(-anchor)).ToArray(),
            Others = input.Movers.OrderBy(m => Vector3.DistanceSquared(m.At, front)).Take(10).Select(m => (m.Solid.Moved(-anchor), m.Velocity)).ToArray(),
            Ribbon = ribbon.Shown, RibbonLevel = ribbon.Level,
            Hits = hits, Feet = feet,
            Corridor = corridor.Shown, CorridorLevel = corridor.Level,
            Gap = gap.Shown, GapLevel = gap.Level,
            Wall = wall.Shown, WallLevel = wall.Level,
            Beacon = beacon.Shown, BeaconLevel = beacon.Level,
            Fans = fans.Shown, FansLevel = fans.Level,
            Banner = banner.Shown, BannerLevel = banner.Level,
            Marked = marked.OrderBy(m => m.Weight).Take(MostMovers).Select(m => m.Mark).ToArray(),
            Thin = MakeThin(input, planned, full, front, palette),
        };
    }

    private Ribbon MakeRibbon(ArTrack fresh, ArTrack plan, float from, float stop, bool shut, bool car, View? view, bool planned,
                              ArInput input, ArPalette palette, float dt)
    {
        int n = fresh.Count;
        var inks = new ArInk[n];
        bool standing = ArMath.Standing(plan);
        // Where the line was moved aside: by comparing with the route if there is one, else all of it.
        ArTrack route = planned && view!.Shifted ? new ArTrack(input.Route) : ArTrack.Empty;
        for (int i = 0; i < n; i++)
        {
            float s = fresh.Along[i];
            ArInk c = palette.Go;
            if (planned && view!.Shifted)
            {
                float aside = 1f;
                if (route.Count > 1)
                {
                    var (_, side, away) = route.Locate(fresh.Points[i]);
                    aside = away < 6f ? ArMath.Smooth(0.08f, 0.3f, MathF.Abs(side)) : 0f;
                }
                c = ArInk.Mix(c, palette.Shift, aside);
            }
            c = ArInk.Mix(c, palette.Slow, ArMath.Slowing(plan, from + s));
            if (stop < float.MaxValue) c = ArInk.Mix(c, palette.Stop, ArMath.Smooth(stop - 16f, stop - 5f, s));
            float end = shut ? 1f : 1f - ArMath.Smooth(MathF.Max(fresh.Length - (car ? 5f : 40f), fresh.Length * 0.3f), fresh.Length, s);
            inks[i] = c.Dim(end * (standing ? 0.55f : 1f));
        }

        // Glide over from what was shown.
        float keep = ArMath.Keep(dt, 0.35f);
        Vector3[] points = fresh.Points;
        if (shown.Count > 1)
        {
            var (s, _, away) = shown.Locate(points[0]);
            origin = away < 5f ? (origin + s) % Pattern : 0f;
            points = fresh.Ease(shown, keep, 5f);
            if (!ReferenceEquals(points, fresh.Points))
                for (int i = 0; i < n; i++)
                {
                    float at = shown.Locate(points[i]).Along;
                    if (at >= shown.Length - 0.01f) continue;
                    int k = Array.BinarySearch(shown.Along, at);
                    k = Math.Clamp(k < 0 ? ~k - 1 : k, 0, shownInks.Length - 2);
                    float t = (at - shown.Along[k]) / (shown.Along[k + 1] - shown.Along[k]);
                    inks[i] = ArInk.Mix(inks[i], ArInk.Mix(shownInks[k], shownInks[k + 1], t), keep);
                }
        }
        var line = new ArTrack(points);
        if (line.Count != n) line = fresh; // easing folded it onto itself: take it as it is
        (shown, shownInks) = (line, inks);

        // Four points across: brighter towards the edges, so the road stays readable in the middle.
        Vector3[] rights = line.Rights();
        var mesh = new Vector3[n * 4];
        var colours = new ArInk[n * 4];
        var corners = new ushort[(n - 1) * 18];
        var (left, right, rails, along) = (new Vector3[n], new Vector3[n], new ArInk[n], new float[n]);
        for (int i = 0, k = 0; i < n; i++)
        {
            Vector3 p = line.Points[i] - anchor + new Vector3(0f, Lift, 0f), r = rights[i] * HalfWidth;
            left[i] = mesh[i * 4] = p - r;
            mesh[i * 4 + 1] = p - r * 0.62f;
            mesh[i * 4 + 2] = p + r * 0.62f;
            right[i] = mesh[i * 4 + 3] = p + r;
            colours[i * 4] = colours[i * 4 + 3] = inks[i].Dim(0.50f);
            colours[i * 4 + 1] = colours[i * 4 + 2] = inks[i].Dim(0.24f);
            rails[i] = inks[i].Light(0.25f).Dim(0.95f);
            along[i] = origin + line.Along[i];
            if (i == 0) continue;
            for (int c = 0; c < 3; c++)
            {
                int a = (i - 1) * 4 + c, b = i * 4 + c;
                corners[k++] = (ushort)a; corners[k++] = (ushort)(a + 1); corners[k++] = (ushort)(b + 1);
                corners[k++] = (ushort)a; corners[k++] = (ushort)(b + 1); corners[k++] = (ushort)b;
            }
        }
        var centre = new ArTrack(line.Points.Select(p => p - anchor + new Vector3(0f, Lift, 0f)).ToArray());
        // It runs a little ahead of the truck; slower when creeping, not at all when the plan is to stand.
        float flow = standing ? 0f : input.Speed + Math.Clamp(2.5f + input.Speed * 0.35f, 2.5f, 9f);
        return new Ribbon(mesh, colours, corners, along, left, right, rails, centre, flow, shut);
    }

    private Gap? MakeGap(Pinch pinch, View view, ArTrack plan, Vector3 forward, ArPalette palette)
    {
        if (!Finite(pinch.At)) return null;
        ArInk leftInk = palette.Gap(pinch.Left), rightInk = palette.Gap(pinch.Right);
        // The outline stays white as long as there is some room: the colour is for the numbers, and for when it gets serious.
        float least = MathF.Min(pinch.Left, pinch.Right);
        ArInk shell = ArInk.Mix(palette.Gap(least), palette.Car, ArMath.Smooth(0.10f, 0.35f, least));
        float y = view.Ghost.Length > 0 ? view.GhostY : pinch.At.Y;
        var ghost = view.Ghost.Select(b => new ArSolid(b, y + Lift, y + Tall).Moved(-anchor)).ToArray();

        // The part that is tight; without a ghost, a truck's width around the path there.
        Box box;
        if (pinch.Unit >= 0 && pinch.Unit < view.Ghost.Length) box = view.Ghost[pinch.Unit];
        else
        {
            Vector3 f = plan.Count > 1 ? plan.At(plan.Locate(pinch.At).Along).Forward : forward;
            box = new Box(new Vector2(pinch.At.X, pinch.At.Z), new Vector2(f.X, f.Z), 3f, HalfWidth);
        }
        float along = Math.Clamp(Vector2.Dot(new Vector2(pinch.At.X, pinch.At.Z) - box.Centre, box.Forward), -box.HalfLength, box.HalfLength);
        Vector2 at = box.Centre + box.Forward * along, r = box.Right;
        Vector3 P(float side) => new Vector3(at.X + r.X * side, y + 1.1f, at.Y + r.Y * side) - anchor;
        float leftAir = Math.Clamp(pinch.Left, 0f, 3f), rightAir = Math.Clamp(pinch.Right, 0f, 3f);
        return new Gap(ghost, pinch.Unit, shell, palette.Car,
            new[] { P(-box.HalfWidth - leftAir), P(-box.HalfWidth), P(box.HalfWidth), P(box.HalfWidth + rightAir) },
            leftInk, rightInk, ArMath.GapText(pinch.Left), ArMath.GapText(pinch.Right), P(0f) + new Vector3(0f, 2.1f, 0f));
    }

    private Corridor? MakeCorridor(View view, Pinch? pinch, ArTrack plan, bool full, Vector3 front, ArPalette palette)
    {
        // Two points per step are too many for a straight road: every so many metres is enough.
        var left = new List<Vector3>();
        var right = new List<Vector3>();
        var (leftInks, rightInks) = (new List<ArInk>(), new List<ArInk>());
        // Where the rig stays within the ribbon, the ribbon's own edge says it all.
        float Beyond(Vector3 p) => plan.Count < 2 ? 1f : 0.12f + 0.88f * ArMath.Smooth(0.08f, 0.30f, plan.Locate(p).Away - HalfWidth);
        ArInk calm = palette.Car.Dim(0.45f);
        ArInk tight = pinch == null ? calm : palette.Gap(MathF.Min(pinch.Left, pinch.Right));
        var up = new Vector3(0f, Lift, 0f) - anchor;
        Vector3 last = new(float.MaxValue);
        foreach (var (l, r) in view.Swept)
        {
            if (!Finite(l) || !Finite(r)) continue;
            Vector3 m = (l + r) / 2f;
            if (left.Count > 0 && Vector3.DistanceSquared(m, last) < 1f) continue;
            float near = pinch == null ? 0f : 1f - ArMath.Smooth(9f, 22f, Vector3.Distance(m, pinch.At));
            float far = 1f - ArMath.Smooth(50f, 75f, Vector3.Distance(m, front));
            left.Add(l + up);
            right.Add(r + up);
            ArInk c = ArInk.Mix(calm, tight, near).Dim(MathF.Max(near, full ? 0.7f * far : 0f));
            leftInks.Add(c.Dim(Beyond(l)));
            rightInks.Add(c.Dim(Beyond(r)));
            last = m;
            if (left.Count >= 90) break;
        }
        return left.Count > 1 ? new Corridor(left.ToArray(), right.ToArray(), leftInks.ToArray(), rightInks.ToArray()) : null;
    }

    private Fans MakeFans(float left, float right, ArTrack plan, float from, Vector3 front, Vector3 forward)
    {
        // Nobody says where the crossing road runs: take it a lane's width and a half past where the plan stops, else past the bumper.
        // Beside the truck itself nobody would see them from the driver's seat.
        const float Past = 6f;
        Vector3 at = front + forward * Past, f = forward;
        if (plan.Count > 1)
            (at, f) = plan.At((ArMath.StopAt(plan) is { } stop && stop > from ? stop : from) + Past);
        return new Fans(at - anchor + new Vector3(0f, Lift, 0f), f, new Vector3(-f.Z, 0f, f.X), left, right, Text(left), Text(right));

        static string Text(float sight) => !float.IsFinite(sight) || sight < 1f ? "" : sight >= Open ? "100 m+" : ArMath.DistanceText(sight);
    }

    private Wall MakeWall(Pinch? pinch, ArTrack plan, float from, Vector3 front, Vector3 forward)
    {
        Vector3 at = front + forward * 8f, f = forward;
        if (plan.Count > 1)
        {
            float stop = ArMath.StopAt(plan) ?? (ArMath.Standing(plan) ? from : -1f);
            float s = pinch != null && Finite(pinch.At) ? plan.Locate(pinch.At).Along : stop < 0f ? plan.Length : 0f;
            // When it is the trailer that does not fit, the nose is past that place already when it has to stop: the wall is for the nose.
            s = MathF.Max(s, MathF.Max(stop, from) + 0.8f);
            (at, f) = plan.At(s);
        }
        else if (pinch != null && Finite(pinch.At)) at = pinch.At;
        return new Wall(at - anchor, new Vector3(-f.Z, 0f, f.X), 2.1f);
    }

    private (Hit[] Hits, Vector3[] Feet) MakeHits((Vector3 At, bool Vehicle)[] hits, Vector3 eyes, ArPalette palette)
    {
        int every = Math.Max(1, (hits.Length + MostHits - 1) / MostHits);
        var made = new List<Hit>(Math.Min(hits.Length, MostHits));
        var feet = new List<Vector3>(made.Capacity);
        Vector3 before = new(float.MaxValue);
        bool was = false;
        for (int i = 0; i < hits.Length; i += every)
        {
            var (p, vehicle) = hits[i];
            if (!Finite(p)) continue;
            Vector3 d = p - eyes;
            float away = MathF.Sqrt(d.X * d.X + d.Z * d.Z);
            float level = 1f - ArMath.Smooth(45f, 75f, away);
            if (level <= 0f) { before = new(float.MaxValue); continue; }
            // Neighbouring beams that met the same wall are joined: the outline of the thing appears.
            bool linked = was == vehicle && Vector3.Distance(p, before) < 0.5f + away * 0.05f * every;
            ArInk ink = vehicle ? palette.Car : palette.Range(away);
            made.Add(new Hit(ink.Dim(level), MathF.Atan2(d.X, -d.Z), vehicle, linked));
            // The beam runs at bumper height: down to the road the truck is on, unless the road climbs or falls away there.
            feet.Add((MathF.Abs(d.Y) < 3f ? p with { Y = eyes.Y + Lift } : p - new Vector3(0f, 1f, 0f)) - anchor);
            (before, was) = (p, vehicle);
        }
        return (made.ToArray(), feet.ToArray());
    }

    private Thin[] MakeThin(ArInput input, bool planned, bool full, Vector3 front, ArPalette palette)
    {
        var thin = new List<Thin>();
        void Add(Vector3[] line, ArInk ink, float metres, bool dashed)
        {
            if (line.Length < 2) return;
            var near = line.Where(p => Finite(p) && Vector3.DistanceSquared(p, front) < 130f * 130f).Take(600).ToArray();
            // Few points, but close enough together near the truck that a part of the line can hide behind something.
            var track = new ArTrack(ArMath.Simplify(near, 0.05f));
            if (track.Count < 2) return;
            float at = track.Locate(front).Along;
            track = track.Resample(MathF.Max(at - 5f, 0f), 130f, 1.5f, 0.04f, 60);
            if (track.Count < 2) return;
            float carry = 0f;
            if (dashed)
            {
                // The line begins at the truck, the dashes must not: carry on from where the last line had them.
                if (dashes.Count > 1 && dashes.Locate(track.Points[0]) is { Away: < 5f } last) carry = (dashesAt + last.Along) % Dash;
                (dashes, dashesAt) = (track, carry);
            }
            thin.Add(new Thin(Relative(track.Points, Lift), ink, metres, dashed, carry));
        }
        if (full)
        {
            Add(input.Gps, ArInk.Of(0xD07CFF, 0.30f), 0.07f, false);
            Add(input.Lane, ArInk.Of(0x7DE8A8, 0.35f), 0.07f, false);
            if (planned) Add(input.Route, palette.Go.Light(0.5f).Dim(0.55f), 0.09f, true); // the way it was before the plan
        }
        if (input.Guide.Length == 2 && (full || input.Steering))
            thin.Add(new Thin(Relative(input.Guide, Lift), input.Steering ? palette.Slow : palette.Slow.Dim(0.5f), 0.12f, !input.Steering, 0f));
        return thin.ToArray();
    }

    private Vector3[] Relative(Vector3[] line, float lift)
    {
        var up = new Vector3(0f, lift, 0f) - anchor;
        var moved = new Vector3[line.Length];
        for (int i = 0; i < line.Length; i++) moved[i] = line[i] + up;
        return moved;
    }

    private static bool Finite(Vector3 v) => float.IsFinite(v.X + v.Y + v.Z);

    private static Vector3 Flat(Vector3 v)
    {
        v.Y = 0f;
        return float.IsFinite(v.X + v.Z) && v.LengthSquared() > 1e-4f ? Vector3.Normalize(v) : Vector3.Zero;
    }

    // ---- painting ----

    private readonly ArBrush brush = new();
    private readonly List<(Vector2 From, Vector2 To)> placed = new();
    private ArInk[] tinted = new ArInk[512];
    private double painted = double.NaN;
    private float phase;
    private ArSolid[] rigNow = Array.Empty<ArSolid>(), othersNow = Array.Empty<ArSolid>();

    /// <summary>The anchor of the picture that Paint would draw now, null when there is nothing to draw.</summary>
    public Vector3? Anchor => frame?.Anchor;

    /// <summary>Where a vehicle (or its trailer) is right now, null when it is gone.</summary>
    public delegate Vector3? Where(int id, int part);

    /// <param name="eye">The camera; makes one with the anchor as its zero.</param>
    /// <param name="time">Same clock as the Build input.</param>
    /// <param name="where">Vehicles move on between two Builds; null: carried on by their speed.</param>
    public void Paint(IArCanvas canvas, Func<Vector3, ArEye> eye, double time, Where? where = null)
    {
        if (frame is not { } f) return;
        ArEye camera = eye(f.Anchor);
        if (!(camera.Scale > 1f) || !float.IsFinite(camera.Scale) || !Finite(camera.Position)) return; // no camera from the game yet
        brush.Begin(canvas, camera);
        placed.Clear();

        float dt = double.IsNaN(painted) ? 0f : Math.Clamp((float)(time - painted), 0f, 0.2f);
        painted = time;
        float age = Math.Clamp((float)(time - f.Time), 0f, 0.3f), ui = camera.Height / 1080f;
        bool moving = Moving;
        if (f.Ribbon != null && moving) phase = (phase + dt * f.Ribbon.Flow) % Pattern;
        if (!moving) time = 0;                  // every pulse stands where it is brightest or in the middle

        float far = MathF.Min(f.Reach, 150f);
        // What hides the road has moved on since the picture was made, like everything else.
        if (rigNow.Length != f.Rig.Length) rigNow = new ArSolid[f.Rig.Length];
        if (othersNow.Length != f.Others.Length) othersNow = new ArSolid[f.Others.Length];
        for (int i = 0; i < rigNow.Length; i++)
        {
            Vector2 go = f.Rig[i].Box.Forward * (f.Speed * age);
            rigNow[i] = f.Rig[i].Moved(new Vector3(go.X, 0f, go.Y));
        }
        for (int i = 0; i < othersNow.Length; i++) othersNow[i] = f.Others[i].Solid.Moved(f.Others[i].Velocity * age);
        brush.Hide(rigNow, othersNow);
        // From the driver's seat the dashboard covers the first metres of the road.
        bool seated = rigNow[0].Grown(0.6f).Holds(camera.Position);
        brush.NearFade = seated ? (5f, 10f) : (3.5f, 9f);
        brush.FarFade = (far * 0.6f, far);

        brush.Behind = ArBrush.Cover.All;
        if (f.Fans != null) PaintFans(f, f.Fans);
        foreach (var t in f.Thin) PaintThin(t);
        if (f.Ribbon != null) PaintRibbon(f, f.Ribbon, age);
        if (f.Corridor != null)
        {
            brush.Level = f.CorridorLevel;
            brush.Stroke(f.Corridor.Left, f.Corridor.LeftInks, 0.05f, 1.2f, 3f * ui);
            brush.Stroke(f.Corridor.Right, f.Corridor.RightInks, 0.05f, 1.2f, 3f * ui);
        }
        if (f.Hits.Length > 0) PaintHits(f, time, ui);
        brush.Behind = ArBrush.Cover.Own;

        // In front of a wall only the part of the rig that does not fit, or nobody finds the wall among the lines.
        if (f.Gap != null) PaintGhost(f.Gap, f.GapLevel, ui, f.Wall != null);
        brush.NearFade = (1.5f, 4f);
        foreach (var m in f.Marked) PaintVehicle(f, m, age, where, ui);
        if (f.Wall != null) PaintWall(f, f.Wall, time, ui);
        brush.FarFade = (f.Reach * 0.9f, f.Reach * 1.1f);
        if (f.Beacon != null) PaintBeacon(f, f.Beacon, time, ui);

        // Words last: nothing covers them.
        brush.Behind = ArBrush.Cover.None;
        brush.NearFade = (0f, 0f);
        brush.Level = 1f;
        if (f.Banner != null) PaintBanner(f, f.Banner, ui);
        if (f.Gap != null) PaintNumbers(f, f.Gap, ui);
        if (f.Beacon != null) PaintSign(f, f.Beacon, ui);
        if (f.Fans is { } g)
        {
            brush.Level = f.FansLevel;
            // Close to the middle, or they are off the screen from the driver's seat.
            PaintWord(g.LeftText, g.From - g.Right * 4f, SightInk(f.Palette, g.LeftSight), 17f, ui);
            PaintWord(g.RightText, g.From + g.Right * 4f, SightInk(f.Palette, g.RightSight), 17f, ui);
        }
        foreach (var m in f.Marked) if (m.Label.Length > 0) PaintTag(m, f, age, where, ui);
        brush.Flush();
    }

    private Span<ArInk> Tinted(int n)
    {
        if (tinted.Length < n) tinted = new ArInk[n * 2];
        return tinted.AsSpan(0, n);
    }

    private void PaintRibbon(Frame f, Ribbon r, float age)
    {
        brush.Level = f.RibbonLevel;
        // The truck has moved on since this was prepared: start where its bumper is now.
        float start = f.Speed * age;
        int n = r.Along.Length;
        Span<ArInk> inks = Tinted(n * 4);
        Span<float> edge = stackalloc float[Math.Min(n, 128)];
        for (int i = 0; i < n; i++)
        {
            float s = r.Along[i] - r.Along[0], into = ArMath.Smooth(start + 0.5f, start + 5f, s);
            // Soft waves that run ahead along the ribbon.
            float wave = r.Flow > 0f && Moving ? MathF.Max(0f, MathF.Cos((r.Along[i] - phase) * MathF.Tau / Pattern)) : 0f;
            float light = 1f + 0.55f * wave * wave * wave;
            edge[i] = into * MathF.Min(light, 1.2f);
            for (int c = 0; c < 4; c++) inks[i * 4 + c] = r.Inks[i * 4 + c].Dim(into * light);
        }
        brush.Mesh(r.Points, inks, r.Corners);

        // The arrows on it.
        if (r.Flow > 0f)
        {
            const float Every = Pattern / 2f;
            float length = r.Middle.Length, first = (phase - r.Along[0]) % Every;
            if (first < 0f) first += Every;
            Span<Vector3> v = stackalloc Vector3[3];
            Span<ArInk> tips = stackalloc ArInk[3];
            for (float s = first; s < MathF.Min(length - 1f, 70f); s += Every)
            {
                float strength = ArMath.Smooth(start + 3f, start + 9f, s) * (1f - ArMath.Smooth(35f, 70f, s)) * (1f - ArMath.Smooth(length - 8f, length - 1f, s));
                if (strength < 0.02f) continue;
                var (p, d) = r.Middle.At(s);
                var right = new Vector3(-d.Z, 0f, d.X);
                v[0] = p - d * 0.35f - right * 0.52f;
                v[1] = p + d * 0.35f;
                v[2] = p - d * 0.35f + right * 0.52f;
                ArInk c = Rail(r, s).Light(0.55f).Dim(0.8f * strength);
                (tips[0], tips[1], tips[2]) = (c.Dim(0.35f), c, c.Dim(0.35f));
                brush.Stroke(v, tips, 0.16f, 1f, 14f);
            }
        }

        // The edges.
        Span<ArInk> rail = inks[..n];
        for (int side = 0; side < 2; side++)
        {
            Vector3[] line = side == 0 ? r.Left : r.Right;
            for (int i = 0; i < n; i++) rail[i] = r.Rails[i].Dim(edge[i]);
            brush.Stroke(line, rail, 0.07f, 1.2f, 6f);
        }

        // Where it will stand: a bar across.
        if (r.Shut)
        {
            ArInk c = f.Palette.Stop.Light(0.15f);
            Vector3 a = r.Left[^1], b = r.Right[^1], out_ = (b - a) * 0.12f;
            brush.Line(a - out_, b + out_, c.Dim(0.35f), c.Dim(0.35f), 0.9f, 2f, 60f, true);
            brush.Line(a - out_, b + out_, c, c, 0.16f, 2f, 14f);
        }
    }

    private static ArInk Rail(Ribbon r, float s)
    {
        float at = r.Along[0] + s;
        int i = Array.BinarySearch(r.Along, at);
        return r.Rails[Math.Clamp(i < 0 ? ~i : i, 0, r.Rails.Length - 1)];
    }

    private void PaintThin(in Thin t)
    {
        brush.Level = 1f;
        ReadOnlySpan<ArInk> ink = stackalloc ArInk[] { t.Ink };
        if (!t.Dashed) { brush.Stroke(t.Points, ink, t.Metres, 1f, 4f); return; }
        // Half a dash's length is line, half is gap.
        float carry = t.Carry;
        for (int i = 0; i + 1 < t.Points.Length; i++)
        {
            Vector3 a = t.Points[i], b = t.Points[i + 1];
            float length = Vector3.Distance(a, b);
            if (length < 0.01f) continue;
            for (float s = -carry; s < length; s += Dash)
            {
                float u = MathF.Max(s, 0f), w = MathF.Min(s + Dash / 2f, length);
                if (w > u) brush.Line(Vector3.Lerp(a, b, u / length), Vector3.Lerp(a, b, w / length), t.Ink, t.Ink, t.Metres, 1f, 4f);
            }
            carry = (carry + length) % Dash;
        }
    }

    private void PaintHits(Frame f, double time, float ui)
    {
        brush.Level = 1f;
        float beam = (float)(time * 0.45 % 1.0) * MathF.Tau; // just under half a turn a second
        int n = f.Hits.Length, first = 0;
        Span<ArInk> low = Tinted(n);
        Span<Vector3> up = stackalloc Vector3[2];
        Span<ArInk> inks = stackalloc ArInk[2];
        for (int i = 0; i < n; i++)
        {
            ref readonly Hit h = ref f.Hits[i];
            float lit = Moving ? ArMath.Sweep(beam, h.Angle) : 0.4f;
            ArInk c = h.Ink.Light(0.4f * lit).Dim(0.65f + 0.35f * lit);
            low[i] = c.Dim(0.75f);
            // The outline low on the ground, and a tick up from it.
            if (i > 0 && !h.Linked) { Outline(first, i, low); first = i; }
            (up[0], up[1]) = (f.Feet[i], f.Feet[i] + new Vector3(0f, h.Vehicle ? 0.45f : 0.8f + 0.4f * lit, 0f));
            (inks[0], inks[1]) = (c, c.Dim(h.Vehicle ? 0.9f : 0.05f));
            brush.Behind = Behind(h);
            brush.Stroke(up, inks, h.Vehicle ? 0.09f : 0.07f, 1.6f, 6f * ui);
        }
        Outline(first, n, low);

        void Outline(int from, int to, Span<ArInk> ink)
        {
            if (to - from < 2) return;
            brush.Behind = Behind(f.Hits[from]);
            brush.Stroke(f.Feet.AsSpan(from, to - from), ink[from..to], 0.06f, 1.4f, 3.5f * ui);
        }

        // Hits on a vehicle lie on its skin: its own box must not hide them.
        static ArBrush.Cover Behind(in Hit h) => h.Vehicle ? ArBrush.Cover.Own : ArBrush.Cover.All;
    }

    private static Vector3 Moved(in Marked m, float age, Where? where, Vector3 anchor)
    {
        Vector3 centre = m.Solid.Corner(0, false) + (m.Solid.Corner(2, false) - m.Solid.Corner(0, false)) / 2f;
        if (where != null)
        {
            if (where(m.Id, m.Part) is { } now && Vector3.Distance(now - anchor, centre) < 8f) return now - anchor - centre;
            return Vector3.Zero;
        }
        return m.Arrow.Length > 1 ? (m.Arrow[1] - m.Arrow[0]) * (age / 0.25f) : Vector3.Zero;
    }

    private void PaintVehicle(Frame f, in Marked m, float age, Where? where, float ui)
    {
        brush.Level = 1f;
        Vector3 by = Moved(m, age, where, f.Anchor);
        ArSolid box = m.Solid.Moved(by).Grown(0.08f);
        ArInk c = m.Ink, soft = m.Ink.Dim(0.30f);
        Span<Vector3> low = stackalloc Vector3[4], high = stackalloc Vector3[4];
        for (int i = 0; i < 4; i++) (low[i], high[i]) = (box.Corner(i, false) + new Vector3(0f, Lift, 0f), box.Corner(i, true));

        // Where it goes in the next two seconds.
        if (m.Arrow.Length > 1)
        {
            int n = m.Arrow.Length;
            Span<Vector3> way = stackalloc Vector3[n];
            Span<ArInk> inks = stackalloc ArInk[n];
            for (int i = 0; i < n; i++) (way[i], inks[i]) = (m.Arrow[i] + by, c.Dim(0.15f + 0.65f * i / (n - 1)));
            brush.Behind = ArBrush.Cover.All; // also behind its own vehicle
            brush.Stroke(way, inks, 0.28f, 1.5f, 16f * ui);
            Vector3 d = way[n - 1] - way[n - 2];
            if (d.LengthSquared() > 1e-4f)
            {
                d = Vector3.Normalize(d);
                Vector3 r = new Vector3(-d.Z, 0f, d.X) * 0.75f, tip = way[n - 1] + d * 1.6f;
                ArInk head = c.Dim(0.85f);
                brush.Quad(tip, way[n - 1] + r, way[n - 1], way[n - 1] - r, head, head, head, head);
            }
            brush.Behind = ArBrush.Cover.Own;
        }

        // The floor lightly filled, the outline of the floor, and the corners of the box.
        brush.Quad(low[0], low[1], low[2], low[3], c.Dim(0.14f), c.Dim(0.14f), c.Dim(0.14f), c.Dim(0.14f));
        brush.Stroke(low, stackalloc ArInk[] { soft }, 0.05f, 1.2f, 3f * ui, true);
        for (int i = 0; i < 4; i++)
        {
            Bracket(high[i], high[(i + 1) % 4], c, ui);
            Bracket(high[i], high[(i + 3) % 4], c, ui);
            Bracket(high[i], low[i], c, ui);
            Bracket(low[i], high[i], c, ui);
            Bracket(low[i], low[(i + 1) % 4], c, ui);
            Bracket(low[i], low[(i + 3) % 4], c, ui);
        }
    }

    // The first part of an edge, fading out.
    private void Bracket(Vector3 corner, Vector3 to, ArInk c, float ui)
    {
        Vector3 d = to - corner;
        float length = d.Length();
        if (length < 0.1f) return;
        brush.Line(corner, corner + d * MathF.Min(0.32f, 1.1f / length), c, c.Dim(0.2f), 0.05f, 1.6f, 3.5f * ui);
    }

    private void PaintGhost(Gap g, float level, float ui, bool alone)
    {
        brush.Level = level;
        Span<Vector3> low = stackalloc Vector3[4], high = stackalloc Vector3[4];
        Span<ArInk> outline = stackalloc ArInk[1];
        for (int u = 0; u < g.Ghost.Length; u++)
        {
            if (alone && u != g.Tight) continue;
            ArSolid solid = g.Ghost[u];
            ArInk c = u == g.Tight ? g.Ink : g.Pale.Dim(0.45f);
            for (int i = 0; i < 4; i++) (low[i], high[i]) = (solid.Corner(i, false), solid.Corner(i, true));
            // Walls of light, strongest at the ground.
            for (int i = 0; i < 4; i++)
                brush.Quad(low[i], low[(i + 1) % 4], high[(i + 1) % 4], high[i], c.Dim(0.15f), c.Dim(0.15f), c.Dim(0f), c.Dim(0f));
            outline[0] = c.Dim(0.9f);
            brush.Stroke(low, outline, 0.06f, 1.5f, 3.5f * ui, true);
            outline[0] = c.Dim(0.22f);
            if (u == g.Tight) brush.Stroke(high, outline, 0.04f, 1f, 2f * ui, true);
            for (int i = 0; i < 4; i++) brush.Line(low[i], high[i], c.Dim(0.75f), c.Dim(0.2f), 0.045f, 1.1f, 2.5f * ui);
        }

        // A caliper from the sides of the truck to what is there.
        Measure(g.Caliper[1], g.Caliper[0], g.LeftInk, ui);
        Measure(g.Caliper[2], g.Caliper[3], g.RightInk, ui);
    }

    private void Measure(Vector3 from, Vector3 to, ArInk c, float ui)
    {
        var up = new Vector3(0f, 0.38f, 0f);
        brush.Line(from, to, c, c, 0.09f, 2f, 6f * ui);
        brush.Line(from - up, from + up, c, c, 0.07f, 1.8f, 5f * ui);
        brush.Line(to - up, to + up, c, c, 0.07f, 1.8f, 5f * ui);
        // Down to the ground, to see where it stands.
        brush.Line(to - up, to with { Y = to.Y - 1.05f }, c.Dim(0.6f), c.Dim(0.1f), 0.04f, 1.1f, 3f * ui);
    }

    private void PaintWall(Frame f, Wall w, double time, float ui)
    {
        brush.Level = f.WallLevel * (0.88f + 0.12f * MathF.Sin((float)(time % 1000.0) * 5f));
        ArInk c = f.Palette.Stop;
        Vector3 a = w.At - w.Right * w.Half, b = w.At + w.Right * w.Half, up = new(0f, 2.4f, 0f);
        brush.Quad(a, b, b + up, a + up, c.Dim(0.62f), c.Dim(0.62f), c.Dim(0.10f), c.Dim(0.10f));
        // Slanted stripes, as on a road block.
        ArInk white = c.Light(0.75f);
        const int Stripes = 7;
        for (int i = 0; i < Stripes; i++)
        {
            float x = (i + 0.25f) / Stripes, y = x + 0.6f / Stripes;
            brush.Quad(Vector3.Lerp(a, b, x) + up * 0.06f, Vector3.Lerp(a, b, x + 0.35f / Stripes) + up * 0.06f,
                       Vector3.Lerp(a, b, MathF.Min(y + 0.35f / Stripes, 1f)) + up * 0.42f, Vector3.Lerp(a, b, y) + up * 0.42f,
                       white.Dim(0.75f), white.Dim(0.75f), white.Dim(0.35f), white.Dim(0.35f));
        }
        ArInk edge = c.Light(0.3f);
        brush.Line(a, b, edge, edge, 0.10f, 2f, 7f * ui);
        brush.Line(a, a + up, edge, edge.Dim(0.2f), 0.07f, 1.5f, 5f * ui);
        brush.Line(b, b + up, edge, edge.Dim(0.2f), 0.07f, 1.5f, 5f * ui);
        brush.Line(a + up * 0.46f, b + up * 0.46f, edge.Dim(0.7f), edge.Dim(0.7f), 0.05f, 1.2f, 4f * ui);
    }

    private void PaintBeacon(Frame f, Beacon b, double time, float ui)
    {
        ArInk c = f.Palette.Spot;
        const int Steps = 36;
        Span<Vector3> ring = stackalloc Vector3[Steps];
        Span<ArInk> one = stackalloc ArInk[1];
        var lift = new Vector3(0f, Lift, 0f);
        void Ring(Span<Vector3> to, float radius)
        {
            for (int i = 0; i < Steps; i++)
            {
                float a = i * MathF.Tau / Steps;
                to[i] = b.At + lift + new Vector3(MathF.Sin(a) * radius, 0f, -MathF.Cos(a) * radius);
            }
        }

        brush.Level = f.BeaconLevel;
        Ring(ring, b.Radius);
        one[0] = c.Dim(0.9f);
        brush.Stroke(ring, one, 0.10f, 1.5f, 5f * ui, true);
        one[0] = c.Dim(0.22f);
        brush.Stroke(ring, one, 0.7f, 3f, 60f * ui, true, true);
        // A wave running outwards.
        float wave = Moving ? (float)(time * 0.5 % 1.0) : 0.35f;
        Ring(ring, b.Radius * (0.25f + 0.75f * wave));
        one[0] = c.Dim(0.6f * (1f - wave) * MathF.Min(wave * 5f, 1f));
        brush.Stroke(ring, one, 0.07f, 1.2f, 4f * ui, true);

        // Which way to stand in it.
        if (b.Forward != Vector3.Zero)
        {
            Vector3 d = b.Forward * MathF.Min(b.Radius * 0.55f, 2f), r = new Vector3(-b.Forward.Z, 0f, b.Forward.X) * MathF.Min(b.Radius * 0.4f, 1.4f);
            Span<Vector3> arrow = stackalloc Vector3[] { b.At + lift - r, b.At + lift + d, b.At + lift + r };
            one[0] = c;
            brush.Stroke(arrow, one, 0.22f, 1.6f, 9f * ui);
        }

        // The beam of light: a core and a glow around it.
        Vector3 top = b.At + new Vector3(0f, 11f, 0f);
        brush.Line(b.At, top, c.Dim(0.30f), c.Dim(0f), 1.5f, 5f, 160f * ui, true);
        brush.Line(b.At, top, c.Light(0.4f).Dim(0.95f), c.Dim(0f), 0.14f, 1.8f, 12f * ui);
    }

    private void PaintFans(Frame f, Fans g)
    {
        brush.Level = f.FansLevel;
        Fan(g.LeftSight, -g.Right);
        Fan(g.RightSight, g.Right);

        void Fan(float sight, Vector3 way)
        {
            if (!float.IsFinite(sight) || sight < 1f) return;
            const int Steps = 8;
            const float Spread = 0.16f; // radians to either side
            bool open = sight >= Open;
            float reach = MathF.Min(sight, 70f);
            ArInk c = SightInk(f.Palette, sight);
            Span<Vector3> p = stackalloc Vector3[Steps * 2];
            Span<ArInk> i = stackalloc ArInk[Steps * 2];
            Span<ushort> k = stackalloc ushort[(Steps - 1) * 6];
            for (int s = 0; s < Steps; s++)
            {
                float a = -Spread + 2f * Spread * s / (Steps - 1);
                Vector3 d = way * MathF.Cos(a) + g.Forward * MathF.Sin(a);
                (p[s * 2], p[s * 2 + 1]) = (g.From + d * 2f, g.From + d * reach);
                (i[s * 2], i[s * 2 + 1]) = (c.Dim(0.26f), c.Dim(open ? 0f : 0.12f));
                if (s == 0) continue;
                int q = (s - 1) * 6, v = s * 2;
                (k[q], k[q + 1], k[q + 2], k[q + 3], k[q + 4], k[q + 5]) =
                    ((ushort)(v - 2), (ushort)(v - 1), (ushort)(v + 1), (ushort)(v - 2), (ushort)(v + 1), (ushort)v);
            }
            brush.Mesh(p, i, k);
            if (open) return;
            Span<Vector3> arc = stackalloc Vector3[Steps];
            for (int s = 0; s < Steps; s++) arc[s] = p[s * 2 + 1];
            brush.Stroke(arc, stackalloc ArInk[] { c }, 0.14f, 1.6f, 8f);
        }
    }

    private static ArInk SightInk(ArPalette palette, float sight) =>
        sight < 40f ? ArInk.Mix(palette.Stop, palette.Slow, ArMath.Smooth(12f, 40f, sight))
                    : ArInk.Mix(palette.Slow, palette.Spot, ArMath.Smooth(40f, 80f, sight));

    // ---- words ----

    // Moves a label up until it no longer covers one that is there already.
    private Vector2 Place(Vector2 from, Vector2 size)
    {
        for (int again = 0; again < 4; again++)
        {
            bool free = true;
            foreach (var (a, b) in placed)
                if (from.X < b.X && from.X + size.X > a.X && from.Y < b.Y && from.Y + size.Y > a.Y)
                {
                    from.Y = a.Y - size.Y - 4f;
                    free = false;
                }
            if (free) break;
        }
        placed.Add((from, from + size));
        return from;
    }

    private static readonly ArInk Dark = ArInk.Of(0x0B0F16, 0.74f), White = ArInk.Of(0xF5F8FC), Grey = ArInk.Of(0xB4BECC);

    // Labels shrink a little with distance, never below what can be read.
    private float LabelSize(Vector3 at, float ui) =>
        ui * (1f - 0.28f * ArMath.Smooth(15f, 90f, Vector3.Distance(at, brush.Eye.Position)));

    private void PaintNumbers(Frame f, Gap g, float ui)
    {
        if (brush.Eye.Screen(g.Label) is not { } at) return;
        brush.Level = f.GapLevel;
        float k = LabelSize(g.Label, ui), px = 22f * k, pad = 12f * k, mark = 7f * k;
        Vector2 a = brush.Measure(g.Left, px, true), b = brush.Measure(g.Right, px, true);
        // The line between the two stays over the middle of the truck, so both halves are as wide as the wider one.
        float half = MathF.Max(a.X, b.X) + pad * 2f + mark * 2.2f, tall = a.Y + pad;
        Vector2 from = Place(new Vector2(at.X - half, at.Y - tall), new Vector2(half * 2f, tall)), to = from + new Vector2(half * 2f, tall);
        float x = from.X + half, y = (from.Y + to.Y) / 2f;
        brush.Panel(from, to, tall / 2f, Dark);
        brush.Panel(new Vector2(x - 0.8f * k, from.Y + tall * 0.24f), new Vector2(x + 0.8f * k, to.Y - tall * 0.24f), 0.5f, White.Dim(0.35f));
        float left = from.X + pad, right = to.X - pad;
        brush.Tip(new Vector2(left, y), new Vector2(left + mark, y - mark * 0.8f), new Vector2(left + mark, y + mark * 0.8f), g.LeftInk);
        brush.Tip(new Vector2(right, y), new Vector2(right - mark, y - mark * 0.8f), new Vector2(right - mark, y + mark * 0.8f), g.RightInk);
        brush.Text(new Vector2(x - pad - a.X, y - a.Y / 2f), g.Left, px, true, g.LeftInk.Light(0.2f));
        brush.Text(new Vector2(x + pad, y - b.Y / 2f), g.Right, px, true, g.RightInk.Light(0.2f));
    }

    private void PaintSign(Frame f, Beacon b, float ui)
    {
        Vector3 head = b.At + new Vector3(0f, 5.5f, 0f);
        if (brush.Eye.Screen(head) is not { } at) return;
        brush.Level = f.BeaconLevel;
        float k = LabelSize(head, ui), px = 19f * k, pad = 11f * k;
        Vector2 a = b.Label.Length > 0 ? brush.Measure(b.Label, px, true) : Vector2.Zero, d = brush.Measure(b.Distance, px, false);
        float space = a.X > 0f && d.X > 0f ? 9f * k : 0f;
        var size = new Vector2(a.X + d.X + space + pad * 2f, MathF.Max(a.Y, d.Y) + pad * 0.9f);
        Vector2 from = Place(new Vector2(at.X - size.X / 2f, at.Y - size.Y / 2f), size);
        brush.Panel(from, from + size, size.Y / 2f, Dark);
        float y = from.Y + size.Y / 2f;
        if (a.X > 0f) brush.Text(new Vector2(from.X + pad, y - a.Y / 2f), b.Label, px, true, White);
        if (d.X > 0f) brush.Text(new Vector2(from.X + pad + a.X + space, y - d.Y / 2f), b.Distance, px, false, f.Palette.Spot);
    }

    private void PaintTag(in Marked m, Frame f, float age, Where? where, float ui)
    {
        ArSolid box = m.Solid.Moved(Moved(m, age, where, f.Anchor));
        Vector3 head = (box.Corner(2, true) + box.Corner(3, true)) / 2f + new Vector3(0f, 0.35f, 0f);
        brush.Level = 0.9f;
        PaintWord(m.Label, head, m.Ink, 15f, ui);
    }

    // One word on a small dark plate, standing on a point.
    private void PaintWord(string word, Vector3 on, ArInk ink, float pixels, float ui)
    {
        if (word.Length == 0 || brush.Eye.Screen(on) is not { } at) return;
        float k = LabelSize(on, ui), px = pixels * k, pad = 6f * k;
        Vector2 a = brush.Measure(word, px, true), size = a + new Vector2(pad * 2f, pad * 0.8f);
        Vector2 from = Place(new Vector2(at.X - size.X / 2f, at.Y - size.Y), size);
        brush.Panel(from, from + size, size.Y / 2f, Dark.Dim(0.85f));
        brush.Text(from + new Vector2(pad, pad * 0.4f), word, px, true, ink);
    }

    /// <summary>How far down the screen the one line of text sits: 0 the top, 1 the bottom.</summary>
    public volatile float BannerHeight = 0.075f;

    private void PaintBanner(Frame f, Banner b, float ui)
    {
        brush.Level = f.BannerLevel;
        float big = 20f * ui, small = 15f * ui, pad = 16f * ui, dial = b.Unsure ? 17f * ui : 5f * ui;
        Vector2 head = brush.Measure(b.Headline, big, true), why = b.Why.Length > 0 ? brush.Measure(b.Why, small, false) : Vector2.Zero;
        float tall = MathF.Max(head.Y + why.Y, b.Unsure ? dial * 2f + 6f * ui : 0f) + 14f * ui;
        float wide = dial * 2f + MathF.Max(head.X, why.X) + pad * 2.8f;
        var from = new Vector2((brush.Eye.Width - wide) / 2f, brush.Eye.Height * BannerHeight - tall / 2f);
        from = Place(from, new Vector2(wide, tall));
        brush.Panel(from, from + new Vector2(wide, tall), 16f * ui, Dark);

        var centre = new Vector2(from.X + pad + dial, from.Y + tall / 2f);
        ArInk state = b.Sure < 0.4f ? f.Palette.Stop : b.Sure < 0.8f ? f.Palette.Slow : f.Wall != null ? f.Palette.Stop : f.Palette.Go;
        if (b.Unsure)
        {
            brush.Arc(centre, dial, 0f, MathF.Tau, 3f * ui, White.Dim(0.16f));
            brush.Arc(centre, dial, 0f, MathF.Tau * MathF.Max(b.Sure, 0.02f), 3.4f * ui, state);
        }
        else brush.Panel(centre - new Vector2(dial), centre + new Vector2(dial), dial, state);

        float x = centre.X + dial + pad * 0.8f, y = from.Y + (tall - head.Y - why.Y) / 2f;
        brush.Text(new Vector2(x, y), b.Headline, big, true, White);
        if (b.Why.Length > 0) brush.Text(new Vector2(x, y + head.Y), b.Why, small, false, Grey);
        if (!b.Unsure) return;
        string number = Percents[(int)MathF.Round(b.Sure * 100f)];
        Vector2 n = brush.Measure(number, 14f * ui, true);
        brush.Text(centre - n / 2f, number, 14f * ui, true, White);
    }

    private static readonly string[] Percents = Enumerable.Range(0, 101).Select(i => i.ToString()).ToArray();
}

/// <summary>Draws into ETS2LA's overlay, behind its windows. Only within a frame, on the overlay's thread.</summary>
public sealed class ArImGuiCanvas : IArCanvas
{
    private ImFontPtr plain, bold;
    private Vector2 corner, white;
    private float scale = 1f;

    /// <summary>Call first in every frame.</summary>
    public void Begin(ImFontPtr plainFont, ImFontPtr boldFont)
    {
        (plain, bold) = (plainFont, boldFont);
        corner = ImGui.GetMainViewport().Pos; // not zero with "multiple viewports" on a second monitor
        white = ImGui.GetFontTexUvWhitePixel();
        ImGuiStylePtr style = ImGui.GetStyle();
        scale = style.FontScaleMain * style.FontScaleDpi; // ImGui multiplies sizes by these; ours are real pixels
        if (!(scale > 0.01f)) scale = 1f;
    }

    public void Triangles(ReadOnlySpan<ArVertex> vertices, ReadOnlySpan<ushort> indices)
    {
        if (vertices.Length == 0 || indices.Length == 0) return;
        ImDrawListPtr list = ImGui.GetBackgroundDrawList();
        list.PrimReserve(indices.Length, vertices.Length);
        uint first = list.VtxCurrentIdx; // after reserving: a full list starts counting afresh
        foreach (ref readonly var v in vertices) list.PrimWriteVtx(v.At + corner, white, v.Colour);
        foreach (ushort i in indices) list.PrimWriteIdx((ushort)(first + i));
    }

    public Vector2 TextSize(string text, float pixels, bool isBold)
    {
        ImGui.PushFont(isBold ? bold : plain, pixels / scale);
        Vector2 size = ImGui.CalcTextSize(text);
        ImGui.PopFont();
        return size;
    }

    public void Text(Vector2 at, string text, float pixels, bool isBold, uint colour)
    {
        ImGui.PushFont(isBold ? bold : plain, pixels / scale);
        // On whole pixels, or small letters get blurred.
        ImGui.GetBackgroundDrawList().AddText(new Vector2(MathF.Round(at.X), MathF.Round(at.Y)) + corner, colour, text);
        ImGui.PopFont();
    }
}

/// <summary>
///  The AR layer in the game: gathers what the other parts know (view, route, vehicles, the rig), prepares the picture on its own
///  thread and paints it in ETS2LA's overlay. Replaces "AR lines": run one of the two.
/// </summary>
public class ArScene : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.arscene",
        Name = "AR drive view",
        Description = "Draws on the road what the truck means to do: the way ahead as a ribbon (blue; amber where it slows; red up to a stop; " +
                      "violet where it goes around something), the room left and right at the tightest spot, the place to stop at, " +
                      "and in Full also the laser hits, the vehicles that matter and how far it can see at a crossing.",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
    };

    public override float TickRate => 15f;      // 25 until 23 Dec; Paint carries everything on between two pictures

    private const string Name = "AutonomyScene";
    private readonly ArPicture picture = new();
    private readonly ArImGuiCanvas canvas = new();
    private readonly ArMotion motion = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly ArPicture.Where where;
    private readonly Func<Vector3, ArEye> eye;

    private volatile View? view;
    private long viewAt, routeAt, laneAt, gpsAt, guideAt;
    private volatile Vector3[] route = Array.Empty<Vector3>(), lane = Array.Empty<Vector3>(), gps = Array.Empty<Vector3>(), guide = Array.Empty<Vector3>();
    private volatile bool steering, registered, live;
    private volatile TrafficVehicle[]? traffic; // the overlay thread's copy for one frame
    private double nextLog;

    public ArScene() : this(ArDensity.Calm) { }

    public ArScene(ArDensity density, bool colourBlind = false)
    {
        (where, eye) = (WhereIs, Camera);
        Density = density;
        ColourBlind = colourBlind;
    }

    /// <summary>How much to draw. May be changed at any time.</summary>
    public ArDensity Density { get => picture.Density; set => picture.Density = value; }

    /// <summary>Colours that work with red-green colour blindness.</summary>
    public bool ColourBlind { get => picture.ColourBlind; set => picture.ColourBlind = value; }

    /// <summary>Arrows and light that run along the road; off, the picture lies still.</summary>
    public bool Moving { get => picture.Moving; set => picture.Moving = value; }

    /// <summary>Where the headline sits, 0 the top of the screen, 1 the bottom.</summary>
    public float BannerHeight { get => picture.BannerHeight; set => picture.BannerHeight = Math.Clamp(value, 0.03f, 0.95f); }

    /// <summary>What the last frames cost on the overlay's thread, milliseconds (smoothed).</summary>
    public float DrawCost { get; private set; }

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        Events.Current.Subscribe<View>("Autonomy.View", OnView);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.Route", OnRoute);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.MyLane", OnLane);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.Gps", OnGps);
        Events.Current.Subscribe<(Vector3[], bool)>("CrossTraffic.Guide", OnGuide);
        live = true;
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        live = false;
        Events.Current.Unsubscribe<View>("Autonomy.View", OnView);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.Route", OnRoute);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.MyLane", OnLane);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.Gps", OnGps);
        Events.Current.Unsubscribe<(Vector3[], bool)>("CrossTraffic.Guide", OnGuide);
        if (registered) OverlayHandler.Current.AR?.UnregisterRenderCallback(Name);
        registered = false;
        picture.Clear();
        view = null;
        route = lane = gps = guide = Array.Empty<Vector3>();
    }

    private void OnView(View v)
    {
        view = v;
        Interlocked.Exchange(ref viewAt, Environment.TickCount64);
    }

    private void OnRoute(Vector3[] points)
    {
        route = points;
        Interlocked.Exchange(ref routeAt, Environment.TickCount64);
    }

    private void OnLane(Vector3[] points)
    {
        lane = points;
        Interlocked.Exchange(ref laneAt, Environment.TickCount64);
    }

    private void OnGps(Vector3[] points)
    {
        gps = points;
        Interlocked.Exchange(ref gpsAt, Environment.TickCount64);
    }

    private void OnGuide((Vector3[] Line, bool Steering) g)
    {
        (guide, steering) = (g.Line, g.Steering);
        Interlocked.Exchange(ref guideAt, Environment.TickCount64);
    }

    // The publisher may be switched off or stuck: old plans must not stay on the road.
    private static bool Fresh(ref long at, int milliseconds) => Environment.TickCount64 - Interlocked.Read(ref at) < milliseconds;

    public override void Tick()
    {
        if (!live) return; // switched off while this tick was on its way
        // The overlay may come up after us.
        if (!registered && OverlayHandler.Current.AR is { } ar)
        {
            ar.RegisterRenderCallback(new ARRenderCallback { Definition = new ARRendererDefinition { Name = Name }, Render3D = Draw });
            registered = true;
        }

        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || Density == ArDensity.Off) { picture.Clear(); return; }
        if (data.paused) return;
        double now = clock.Elapsed.TotalSeconds;
        ArSolid[] rig = ReadRig(data);
        if (rig.Length == 0) { picture.Clear(); return; }

        picture.Build(new ArInput
        {
            Time = now,
            View = Fresh(ref viewAt, 1000) ? view : null,
            Rig = rig,
            Speed = MathF.Abs(data.truckFloat.speed) < 0.3f ? 0f : data.truckFloat.speed,
            Movers = ReadTraffic(rig[0], now),
            Route = Fresh(ref routeAt, 3000) ? route : Array.Empty<Vector3>(),
            Lane = Fresh(ref laneAt, 3000) ? lane : Array.Empty<Vector3>(),
            Gps = Fresh(ref gpsAt, 3000) ? gps : Array.Empty<Vector3>(),
            Guide = Fresh(ref guideAt, 3000) ? guide : Array.Empty<Vector3>(),
            Steering = steering,
            Reach = Math.Clamp(OverlaySettingsHandler.Current.GetSettings().MaxARDistance, 30f, 500f),
        });
    }

    private static ArSolid[] ReadRig(GameTelemetryData data)
    {
        // Not Rig.Read: that one also keeps the traffic's tracks, on its own thread.
        int wheels = Math.Clamp(data.configUI.truckWheelCount, 0, 16);
        if (wheels == 0) return Array.Empty<ArSolid>();
        var units = new List<Unit>
        {
            Geometry.Truck(data.truckPlacement.coordinate.ToVector3(), (float)data.truckPlacement.rotation.X,
                           data.configVector.truckWheelPositions.Take(wheels), -data.configVector.truckHookPosition.Z),
        };
        foreach (var t in data.trailers)
        {
            int n = Math.Clamp(t.comUI.wheelCount, 0, 16);
            if (t.comBool.attached && n > 0)
                units.Add(Geometry.Trailer(t.comDouble.worldPosition, t.comDouble.worldRotation.X, t.comVector.hookPosition, t.comVector.wheelPositions.Take(n)));
        }
        return units.Select(u =>
        {
            float a = u.Heading * MathF.Tau, middle = (u.Front + u.Rear) / 2f;
            var f = new Vector2(-MathF.Sin(a), -MathF.Cos(a));
            var box = new Box(new Vector2(u.Origin.X, u.Origin.Z) + f * middle, f, MathF.Abs(u.Front - u.Rear) / 2f, 1.27f);
            return new ArSolid(box, u.Origin.Y, u.Origin.Y + 3.9f);
        }).ToArray();
    }

    private ArMover[] ReadTraffic(ArSolid truck, double now)
    {
        TrafficVehicle[]? vehicles = TrafficProvider.Current.GetCurrentTrafficData()?.vehicles;
        if (vehicles == null) return Array.Empty<ArMover>();
        var movers = new List<ArMover>();
        var here = new Vector3(truck.Box.Centre.X, truck.Lo, truck.Box.Centre.Y);
        foreach (var v in vehicles)
        {
            if (v == null || v.Position == Vector3.Zero || Vector3.Distance(v.Position, here) > 160f) continue;
            if (Make(v, v.id, 0, v.speed) is { } m) movers.Add(m);
            for (int i = 0; i < Math.Min((int)v.trailer_count, v.trailers?.Length ?? 0); i++)
                if (v.trailers![i] is { } t && t.Position != Vector3.Zero && Make(t, v.id, i + 1, v.speed) is { } mt) movers.Add(mt);
        }
        motion.Forget(now - 3.0);
        return movers.ToArray();

        ArMover? Make(BaseVehicle b, int id, int part, float speed)
        {
            List<Vector3> c = b.GetCornersOnGround();
            Vector3 axis = c[0] - c[3], side = c[1] - c[0];
            var centre = new Vector2(b.Position.X, b.Position.Z);
            float length = new Vector2(axis.X, axis.Z).Length(), width = new Vector2(side.X, side.Z).Length(), low = b.Position.Y - b.Size.Y / 2f;
            if (!float.IsFinite(length + width + low + centre.X + centre.Y) || length < 0.5f || width < 0.3f || length > 40f) return null;
            var (f, turn) = motion.Step(id * 8 + part, centre, new Vector2(axis.X, axis.Z), speed, now);
            // Heights are those of a tilted box on a slope: the two ends differ, the middle is what we stand it on.
            return new ArMover(id, part, new ArSolid(new Box(centre, f, length / 2f, width / 2f), low, low + b.Size.Y),
                               new Vector3(f.X, 0f, f.Y) * MathF.Abs(speed), turn);
        }
    }

    private Vector3? WhereIs(int id, int part)
    {
        TrafficVehicle[]? all = traffic;
        if (all == null) return null;
        foreach (var v in all)
        {
            if (v == null || v.id != id || v.Position == Vector3.Zero) continue;
            BaseVehicle? b = part == 0 ? v : v.trailers != null && part <= v.trailers.Length ? v.trailers[part - 1] : null;
            return b == null || b.Position == Vector3.Zero ? null : b.Position - new Vector3(0f, b.Size.Y / 2f, 0f);
        }
        return null;
    }

    private static ArEye Camera(Vector3 anchor)
    {
        ARRenderer ar = OverlayHandler.Current.AR;
        // The game keeps its camera within a 512 m map square: ETS2LA tells where our zero lies in it.
        Matrix4x4 look = ar.GetViewMatrix();
        Vector3 origin = ar.ARCoordinateToVector3(new ARCoordinate(anchor, ARCoordinateCenter.World));
        return new ArEye(look, ar.GetProjectionMatrix(), origin, OverlayHandler.Current.OverlayWidth, OverlayHandler.Current.OverlayHeight);
    }

    // On the overlay's thread. ETS2LA would log an exception from here in every frame, so none gets out.
    private void Draw()
    {
        if (!live || picture.Anchor == null) return;
        long start = Stopwatch.GetTimestamp();
        try
        {
            if (OverlayHandler.Current.AR == null || !OverlaySettingsHandler.Current.GetSettings().RenderAR) return;
            var fonts = OverlayHandler.Current.Fonts;
            ImFontPtr plain = fonts.TryGetValue(FontStyle.Medium, out var p) ? p : ImGui.GetFont();
            canvas.Begin(plain, fonts.TryGetValue(FontStyle.SemiBold, out var b) ? b : plain);
            traffic = TrafficProvider.Current.GetCurrentTrafficData()?.vehicles;
            picture.Paint(canvas, eye, clock.Elapsed.TotalSeconds, where);
        }
        catch (Exception e)
        {
            double now = clock.Elapsed.TotalSeconds;
            if (now >= nextLog)
            {
                Logger.Error($"FSD Awareness: {Info.Name}: drawing: {e.Message}");
                nextLog = now + 10.0;
            }
        }
        DrawCost += ((float)Stopwatch.GetElapsedTime(start).TotalMilliseconds - DrawCost) * 0.05f;
    }
}
