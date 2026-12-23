using System.Numerics;
using Autonomy;

/// <summary>The sums behind the AR drawing: the camera, the ribbon, the numbers at the tight spot, which vehicles matter.</summary>
static class ArMathTests
{
    // Straight north (z falls), as the crosstest scenes have it.
    static Vector3[] North(float from, float to, float x = 0f, float step = 5f) =>
        Enumerable.Range(0, (int)((to - from) / step) + 1).Select(i => new Vector3(x, 0f, -(from + i * step))).ToArray();

    static bool Near(float a, float b, float by = 0.01f) => MathF.Abs(a - b) <= by;
    static bool Near(Vector3 a, Vector3 b, float by = 0.01f) => Vector3.Distance(a, b) <= by;

    // A camera 3 m up looking north, 1920 x 1080, 60 degrees.
    static ArEye Eye(Vector3 at, Vector3 to, Vector3 origin = default) =>
        new(Matrix4x4.CreateLookAt(at, to, Vector3.UnitY), Matrix4x4.CreatePerspectiveFieldOfView(MathF.PI / 3f, 16f / 9f, 0.1f, 1000f), origin, 1920f, 1080f);

    static ArSolid Solid(float x, float z, Vector2 forward, float length = 4.5f, float width = 1.8f, float high = 1.5f) =>
        new(new Box(new Vector2(x, z), forward, length / 2f, width / 2f), 0f, high);

    static ArMover Mover(float x, float z, Vector2 forward, float speed, float turn = 0f) =>
        new(1, 0, Solid(x, z, forward), new Vector3(forward.X, 0f, forward.Y) * speed, turn);

    public static void Run(Action<string, bool> check)
    {
        Camera(check);
        Lines(check);
        Plans(check);
        Words(check);
        Colours(check);
        Hiding(check);
        Vehicles(check);
    }

    static void Camera(Action<string, bool> check)
    {
        ArEye eye = Eye(new(0f, 3f, 0f), new(0f, 3f, -10f));
        check("what is straight ahead lands in the middle of the screen", eye.Screen(new(0f, 3f, -20f)) is { } m && Near(m.X, 960f, 0.1f) && Near(m.Y, 540f, 0.1f));
        check("the road is below the middle, east is to the right when looking north",
            eye.Screen(new(2f, 0f, -20f)) is { } r && r.X > 960f && r.Y > 540f);
        check("depth is in metres", Near(eye.Project(new(0f, 0f, -20f)).Z, 20f));
        check("what is behind the camera is not on the screen", eye.Screen(new(0f, 0f, 5f)) == null);
        check("what is closer than the near limit is not on the screen either", eye.Screen(new(0f, 3f, -0.3f)) == null);
        check("a metre at 20 m is as tall as the scale says",
            eye.Screen(new(0f, 2f, -20f)) is { } a && eye.Screen(new(0f, 3f, -20f)) is { } b && Near(a.Y - b.Y, eye.Scale / 20f, 0.1f));

        Vector3 front = new(1f, 0f, -10f), back = new(1f, 0f, 10f);
        float t = ArEye.Cut(eye.Project(front), eye.Project(back));
        check("a line that runs past the camera is cut exactly at the near limit", Near(eye.Project(Vector3.Lerp(front, back, t)).Z, ArEye.Near));
        check("the cut stays on the line when the end is only just too close", ArEye.Cut(new(0f, 0f, 0.6f), new(0f, 0f, 0.5f)) == 0f);

        // The game's map squares: the same picture with the zero moved.
        var origin = new Vector3(-300f, 40f, 200f);
        ArEye moved = Eye(new Vector3(0f, 3f, 0f) + origin, new Vector3(0f, 3f, -10f) + origin, origin);
        check("moving the drawing's zero does not move the picture",
            Vector2.Distance(moved.Screen(new(2f, 0f, -20f))!.Value, eye.Screen(new(2f, 0f, -20f))!.Value) < 0.05f && Near(moved.Position, new(0f, 3f, 0f)));
    }

    static void Lines(Action<string, bool> check)
    {
        var broken = new ArTrack(new[] { new Vector3(0, 0, 0), new(0, 0, -0.01f), new(float.NaN, 0, -3), new(0, 0, -5), new(0, float.PositiveInfinity, -7), new(0, 0, -10) });
        check("doubled and broken points are left out", broken.Count == 3 && Near(broken.Length, 10f));
        check("a line of one point or none does no harm", new ArTrack(new[] { Vector3.One }).Resample(0f, 50f, 1f, 0f, 20).Count == 0 && ArTrack.Empty.Length == 0f);
        check("speeds that do not match the points are ignored", new ArTrack(North(0, 20), new[] { 1f, 2f }).Values.Length == 0);

        var north = new ArTrack(North(0, 100));
        var (along, side, away) = north.Locate(new(2f, 0f, -30f));
        check("a point 2 m to the right of the line is at side +2", Near(along, 30f) && Near(side, 2f) && Near(away, 2f));
        check("beyond the end the distance grows but not the way along", north.Locate(new(0f, 0f, -110f)) is var e && Near(e.Along, 100f) && Near(e.Away, 10f));
        check("to the right of a line going north is east", north.Rights().All(r => Near(r, Vector3.UnitX)));

        var bend = new ArTrack(Enumerable.Range(0, 19).Select(i => new Vector3(30f - 30f * MathF.Cos(i * MathF.PI / 36f), 0f, -30f * MathF.Sin(i * MathF.PI / 36f))).ToArray());
        ArTrack fine = bend.Resample(0f, 999f, 0.5f, 0f, 500);
        check("a coarse bend is drawn round: within 2 cm of the circle", fine.Points.All(p => Near(Vector3.Distance(p, new(30f, 0f, 0f)), 30f, 0.02f)));
        check("the curve still ends where the line ends", Near(fine.Points[^1], bend.Points[^1]));
        ArTrack grown = north.Resample(10f, 60f, 1f, 0.05f, 100);
        check("points lie closer together near the start than far away", grown.Along[1] < 1.1f && grown.Along[^2] - grown.Along[^3] > 2f);
        check("it starts and ends where it was asked to", Near(grown.Points[0].Z, -10f) && Near(grown.Points[^1].Z, -70f));
        check("never more points than allowed", north.Resample(0f, 100f, 0.1f, 0f, 40).Count == 40);

        var wobble = Enumerable.Range(0, 101).Select(i => new Vector3(i % 2 * 0.01f, 0f, -i)).Append(new(20f, 0f, -120f)).ToArray();
        check("a centimetre of wobble is simplified away, a corner stays", ArMath.Simplify(wobble, 0.05f) is { Length: >= 3 and <= 5 } s && s.Contains(wobble[100]) | s.Contains(wobble[99]));

        var beside = new ArTrack(North(0, 100, 1f));
        Vector3[] eased = north.Ease(beside, 0.5f, 5f);
        check("the ribbon glides: half way to a line that jumped by a metre", eased.Take(15).All(p => Near(p.X, 0.5f)));
        check("it settles within the time it was given", ArMath.Keep(0.35f, 0.35f) < 0.06f && ArMath.Keep(0f, 0.35f) == 1f);
        check("a line somewhere else altogether is taken at once", ReferenceEquals(north.Ease(new ArTrack(North(0, 100, 30f)), 0.9f, 5f), north.Points));
    }

    static void Plans(Action<string, bool> check)
    {
        ArTrack Plan(params float[] speeds) => new(North(0, (speeds.Length - 1) * 5f), speeds);
        check("a plan that brakes to a stand stops there", ArMath.StopAt(Plan(8f, 7f, 5f, 3f, 0f, 0f)) is { } s && Near(s, 20f));
        check("a plan that starts from standing and goes on does not stop", ArMath.StopAt(Plan(0f, 1f, 3f, 5f)) == null);
        check("a plan to stand still stops nowhere ahead, it is standing", ArMath.StopAt(Plan(0f, 0f, 0f)) == null && ArMath.Standing(Plan(0f, 0f, 0f)));
        check("a plan without speeds is neither stopping nor standing", ArMath.StopAt(new ArTrack(North(0, 50))) == null && !ArMath.Standing(new ArTrack(North(0, 50))));
        check("braking is seen where it happens and not before", ArMath.Slowing(Plan(10f, 10f, 10f, 10f, 8f, 6f, 4f), 25f) > 0.9f && ArMath.Slowing(Plan(10f, 10f, 10f, 10f, 8f, 6f, 4f), 5f) == 0f);
        check("letting it roll out is not shown as braking", ArMath.Slowing(Plan(10f, 9.95f, 9.9f, 9.85f, 9.8f), 10f) < 0.05f);

        var fader = new ArFader<string>();
        fader.Step("a", 0.1f, 0.3f, 0.4f);
        float first = fader.Level;
        fader.Step("b", 0.3f, 0.3f, 0.4f);
        bool up = fader.Level == 1f && fader.Shown == "b";
        fader.Step(null, 0.2f, 0.3f, 0.4f);
        check("things fade in, and keep showing the last state while they fade out", first is > 0.3f and < 0.4f && up && fader.Shown == "b" && Near(fader.Level, 0.5f));
        fader.Step(null, 1f, 0.3f, 0.4f);
        check("and are gone after that", fader.Shown == null && fader.Level == 0f);
        check("the laser's highlight trails the beam and never runs ahead of it",
            Near(ArMath.Sweep(1f, 1f), 1f) && ArMath.Sweep(1f, 0.5f) is > 0.2f and < 0.6f && ArMath.Sweep(1f, 1.2f) == 0f && ArMath.Sweep(0.2f, MathF.Tau - 0.2f) > 0.4f);
    }

    static void Words(Action<string, bool> check)
    {
        check("room is told in centimetres up to a metre", ArMath.GapText(0.384f) == "38 cm" && ArMath.GapText(0.994f) == "99 cm");
        check("in metres above that, and no more exactly than it is known", ArMath.GapText(1.42f) == "1.4 m" && ArMath.GapText(3f) == "3 m+");
        check("too narrow is a negative number", ArMath.GapText(-0.12f) == "-12 cm");
        check("nearly touching is 0 cm, without a minus", ArMath.GapText(-0.002f) == "0 cm");
        check("unknown room is a question mark", ArMath.GapText(float.NaN) == "?");
        check("distances get rounder with distance", ArMath.DistanceText(37.4f) == "37 m" && ArMath.DistanceText(243f) == "240 m" && ArMath.DistanceText(1240f) == "1.2 km");
    }

    static void Colours(Action<string, bool> check)
    {
        check("colours are packed the way ImGui wants them: alpha, blue, green, red", ArInk.Of(0x112233, 1f).Packed == 0xFF332211u);
        check("too much light does not wrap around to black", new ArInk(1.4f, -0.2f, 0.5f, 3f).Packed == 0xFF8000FFu);
        foreach (var (name, p) in new[] { ("normal", ArPalette.Normal), ("colour-blind", ArPalette.Safe) })
        {
            check($"{name}: no room has the colour of stop, unknown room as well", p.Gap(-1f) == p.Stop && p.Gap(float.NaN) == p.Stop);
            check($"{name}: colours change step by step with the room", Enumerable.Range(0, 120).All(i => Apart(p.Gap(i * 0.01f), p.Gap(i * 0.01f + 0.01f)) < 0.12f));
        }
        // Red-green blindness (deuteranopia, after Machado 2009, on linear light).
        static Vector3 Seen(ArInk c)
        {
            static float Lin(float v) => v <= 0.04045f ? v / 12.92f : MathF.Pow((v + 0.055f) / 1.055f, 2.4f);
            var (r, g, b) = (Lin(c.R), Lin(c.G), Lin(c.B));
            var o = new Vector3(0.367322f * r + 0.860646f * g - 0.227968f * b, 0.280085f * r + 0.672501f * g + 0.047413f * b, -0.011820f * r + 0.042940f * g + 0.968881f * b);
            static float Out(float v) => v <= 0.0031308f ? 12.92f * MathF.Max(v, 0f) : 1.055f * MathF.Pow(MathF.Min(v, 1f), 1f / 2.4f) - 0.055f;
            return new(Out(o.X), Out(o.Y), Out(o.Z));
        }
        ArPalette safe = ArPalette.Safe;
        var plans = new[] { safe.Go, safe.Slow, safe.Stop, safe.Shift };
        check("the colour-blind set keeps go, slow, stop and shifted apart for red-green blind eyes",
            plans.SelectMany((a, i) => plans.Skip(i + 1).Select(b => Vector3.Distance(Seen(a), Seen(b)))).Min() > 0.3f);
        check("and tight apart from roomy", Vector3.Distance(Seen(safe.Gap(0.05f)), Seen(safe.Gap(1.2f))) > 0.4f);
        static float Apart(ArInk a, ArInk b) => Vector3.Distance(new(a.R, a.G, a.B), new(b.R, b.G, b.B));
    }

    static void Hiding(Action<string, bool> check)
    {
        ArSolid trailer = Solid(0f, 0f, new(0f, -1f), 13.6f, 2.5f, 4f);
        var above = new Vector3(0f, 9f, 20f);
        var shade = new ArShade(trailer, above);
        check("the road under the own trailer is hidden", shade.Hides(new(0f, 0.05f, 0f)));
        check("the road well ahead of it is not", !shade.Hides(new(0f, 0.05f, -40f)));
        check("the road beside it is not", !shade.Hides(new(4f, 0.05f, 0f)));
        check("what is in front of it is not", !shade.Hides(new(0f, 0.05f, 12f)));
        check("turning the box turns what it hides", new ArShade(Solid(0f, 0f, new(1f, 0f), 13.6f, 2.5f, 4f), above).Hides(new(5f, 0.05f, -1f)) && !shade.Hides(new(5f, 0.05f, -1f)));

        // The quick test against walking along the line of sight.
        var random = new Random(11);
        float R(float a, float b) => a + (b - a) * random.NextSingle();
        int wrong = 0, hidden = 0;
        for (int i = 0; i < 3000; i++)
        {
            float a = R(0f, 6.28f);
            ArSolid box = Solid(R(-9, 9), R(-9, 9), new(MathF.Cos(a), MathF.Sin(a)), R(2, 14), R(1.5f, 3), R(1, 4));
            Vector3 eye = new(R(-30, 30), R(1, 12), R(-30, 30)), p = new(R(-14, 14), 0.05f, R(-14, 14)); // around the boxes, so that many are hidden
            if (box.Holds(eye) || box.Holds(p)) continue;
            bool Through(float by) => Enumerable.Range(0, 1500).Any(k => (box with { Box = box.Box with { HalfLength = box.Box.HalfLength + by, HalfWidth = box.Box.HalfWidth + by }, Hi = box.Hi + by, Lo = box.Lo - by }).Holds(Vector3.Lerp(eye, p, k / 1500f)));
            bool said = new ArShade(box, eye).Hides(p);
            if (said) hidden++;
            // Grazing by a few centimetres may go either way.
            if (said ? !Through(0.05f) : Through(-0.05f)) wrong++;
        }
        check("3000 random boxes: hidden is what walking along the line of sight finds hidden", wrong == 0 && hidden > 200);
        check("a camera inside the cab is noticed", Solid(0f, 0f, new(0f, -1f), 6f, 2.5f, 3.9f).Holds(new(-0.5f, 2.5f, -1f)));
        check("the corners go round: front left, front right, rear right, rear left",
            Near(trailer.Corner(0, false), new(-1.25f, 0f, -6.8f)) && Near(trailer.Corner(1, true), new(1.25f, 4f, -6.8f)) && Near(trailer.Corner(3, false), new(-1.25f, 0f, 6.8f)));
    }

    static void Vehicles(Action<string, bool> check)
    {
        var path = new ArTrack(North(0, 110));
        Vector2 north = new(0f, -1f), south = new(0f, 1f), east = new(1f, 0f), west = new(-1f, 0f);
        ArRole Role(ArMover m, float speed = 15f) => ArJudge.Role(m, path, speed).Role;
        check("the one ahead in the lane at the same speed is the lead", Role(Mover(0f, -40f, north, 15f)) == ArRole.Lead);
        check("the distance to it is to its rear, not to its middle", Near(ArJudge.Role(Mover(0f, -40f, north, 15f), path, 15f).Along, 37.75f));
        check("one standing in the lane is closing in", Role(Mover(0f, -40f, north, 0f)) == ArRole.Closing);
        check("one coming head-on in the lane is closing in, sooner still", ArJudge.Role(Mover(0f, -60f, south, 10f), path, 15f) is { Role: ArRole.Closing, Seconds: < 2.5f });
        check("one in the next lane gets no frame", Role(Mover(3.6f, -40f, north, 12f)) == ArRole.None && Role(Mover(-3.6f, -40f, south, 20f)) == ArRole.None);
        check("one behind gets none", Role(Mover(0f, 15f, north, 25f)) == ArRole.None);
        check("one from the side that will cross is crossing", Role(Mover(18f, -30f, west, 8f)) == ArRole.Crossing);
        check("one from the side that drives away is not", Role(Mover(18f, -30f, east, 8f)) == ArRole.None);
        check("one parked beside the road is not", Role(Mover(6f, -30f, west, 0f)) == ArRole.None);
        check("one on the bridge above is not ahead of us", Role(Mover(0f, -40f, north, 0f) with { Solid = Solid(0f, -40f, north) with { Lo = 6f, Hi = 7.5f } }) == ArRole.None);

        Vector3[] straight = Mover(0f, 0f, north, 10f).Ahead(2f, 8), left = Mover(0f, 0f, north, 10f, 0.4f).Ahead(2f, 8);
        check("the arrow starts at the nose and is two seconds long", Near(straight[0], new(0f, 0f, -2.25f)) && Near(straight[^1], new(0f, 0f, -22.25f)));
        check("turning left bends it to the west when going north", left[^1].X < -5f);

        var motion = new ArMotion();
        (Vector2 F, float Turn) got = default;
        for (int i = 0; i < 50; i++) got = motion.Step(7, new(0f, -i * 0.4f), south, 10f, i * 0.04); // the box says south, it moves north
        check("a vehicle's front is where it goes, whatever its box says", Vector2.Distance(got.F, north) < 0.01f && got.Turn == 0f);
        var circle = new ArMotion();
        for (int i = 0; i < 75; i++)
        {
            float a = i * 0.04f * 0.3f; // 0.3 rad/s to the left, starting north
            var f = new Vector2(-MathF.Sin(a), -MathF.Cos(a));
            got = circle.Step(7, new Vector2(-1f + MathF.Cos(a), -MathF.Sin(a)) * (10f / 0.3f), f, 10f, i * 0.04);
        }
        check("its rate of turn is measured, left positive", Near(got.Turn, 0.3f, 0.02f));
        motion.Step(7, new(500f, 0f), east, 10f, 2.0);
        check("a number that is given to another vehicle starts afresh", Vector2.Distance(motion.Step(7, new(500.1f, 0f), east, 10f, 2.04).Forward, east) < 0.01f);
        motion.Forget(100.0);
        check("forgetting while it holds vehicles does no harm", motion.Step(7, new(0f, 0f), west, 0f, 100.0).Forward == west);
    }
}
