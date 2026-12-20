using System.Numerics;
using CrossTraffic;

static class TollGuideTests
{
    // Road runs north (-z). Booth row 90 m ahead: posts every 7.2 m. The real opening you should
    // use is 3 m right of the post at x = 0, so x = 3. The route (map) runs at x = 1.5.
    static (float AtRow, float Worst, bool HeldTillClear, float? LastSteer, List<string> Notes, bool EverOn) Sim(
        float startX, float routeX, float plantGain = -0.13f, float speed = 8f, bool youSteerAt60 = false, float? gain = -0.13f,
        int posts = 3)
    {
        var g = new TollGuide();
        var noise = new Random(3);
        var delay = new Queue<float>(Enumerable.Repeat(0f, 2));
        double x = startX, z = 0, psi = 0, kappa = 0; // psi: radians right of north
        float rowZ = -90f, rig = 16.5f;
        var postList = Enumerable.Range(0, posts).Select(i => new Post(i, new Vector2(posts == 1 ? 0f : -7.2f + 7.2f * i, rowZ), 3)).ToList();
        var route = Enumerable.Range(0, 40).Select(i => new Vector2(routeX, 20 - 5 * i)).ToList();
        float atRow = 99, worst = 0; bool held = false, everOn = false; float? lastSteer = null; var notes = new List<string>();
        for (double t = 0; t < 30; t += 0.1)
        {
            var fwd = new Vector2((float)Math.Sin(psi), -(float)Math.Cos(psi));
            var front = new Vector2((float)x, (float)z);
            bool you = youSteerAt60 && z < -30;
            float measured = (float)kappa + (float)(noise.NextDouble() - 0.5) * 0.004f;
            var o = g.Step(new GuideView(t + 1, true, true, speed, gain, you, front, fwd, rig, measured, postList, route));
            if (o.Note != null) notes.Add(o.Note);
            if (g.Now == TollGuide.State.On) everOn = true;
            if (o.Steer != null) lastSteer = o.Steer;
            float rearZ = (float)z + rig;
            if (Math.Abs(z - rowZ) < 0.5) atRow = (float)x - 3f;
            if (g.Now == TollGuide.State.On) worst = MathF.Max(worst, MathF.Abs((float)x - 3f) * (z < rowZ + 40 ? 1 : 0));
            if (rearZ < rowZ - 6 && rearZ > rowZ - 7 && g.Now == TollGuide.State.On) held = true;
            delay.Enqueue(o.Steer ?? 0f);
            float s = delay.Dequeue();
            kappa += (plantGain * s - kappa) * 0.1 / 0.5;
            psi += kappa * speed * 0.1;
            x += speed * 0.1 * Math.Sin(psi); z -= speed * 0.1 * Math.Cos(psi);
        }
        return (atRow, worst, held, lastSteer, notes, everOn);
    }

    public static void Run(Action<string, bool> check)
    {
        var a = Sim(1.5f, 1.5f);
        check($"toll: route 1.5 m off the booth: through its middle ({a.AtRow:F2} m off at the barrier)", MathF.Abs(a.AtRow) < 0.4f);
        check($"toll: says where the route was ({string.Join(" | ", a.Notes)})", a.Notes.Any(n => n.Contains("1.5 m right of the route")));
        check("toll: holds until the trailer is past", a.HeldTillClear);
        check($"toll: hands back with a last 0 ({a.LastSteer})", a.LastSteer == 0f && a.Notes.Any(n => n.Contains("through")));

        var b = Sim(1.5f, 1.5f, speed: 3f);
        check($"toll: creeping at 11 km/h also lines up ({b.AtRow:F2})", MathF.Abs(b.AtRow) < 0.4f);
        var c = Sim(1.5f, 1.5f, speed: 13f);
        check($"toll: at 47 km/h also lines up ({c.AtRow:F2})", MathF.Abs(c.AtRow) < 0.5f);
        var d = Sim(3f, 3f);
        check($"toll: route already right: stays in the middle ({d.AtRow:F2})", MathF.Abs(d.AtRow) < 0.3f);
        var e = Sim(1.5f, 1.5f, posts: 1);
        check($"toll: a single barrier works too ({e.AtRow:F2})", MathF.Abs(e.AtRow) < 0.4f);
        var f = Sim(1.5f, 1.5f, plantGain: +0.13f);
        check($"toll: wrong sign: stops before 2.5 m ({f.Worst:F2}; {string.Join(" | ", f.Notes)})", f.Notes.Any(n => n.Contains("drifting")) && f.Worst < 2.6f);
        var g = Sim(1.5f, 1.5f, youSteerAt60: true);
        check($"toll: you steer: lets go at once ({string.Join(" | ", g.Notes)})", g.Notes.Any(n => n.Contains("you steered")) && g.LastSteer == 0f);
        var h = Sim(1.5f, 1.5f, gain: null);
        check("toll: nothing learned: does nothing", !h.EverOn && h.LastSteer == null);
        var i = Sim(-6f, -6f);
        check($"toll: other booth on the route: takes that one ({i.Notes.FirstOrDefault()})", i.EverOn);
    }
}
