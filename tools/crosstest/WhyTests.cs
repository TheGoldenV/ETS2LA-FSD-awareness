using CrossTraffic;
using FsdAwareness;

static class WhyTests
{
    public static void Run(Action<string, bool> check)
    {
        var w = new WhyLog();
        w.Claim(10, "Auto overtake: Preparing to change lanes: passing a 70 km/h vehicle");
        string a = w.Action(12, "t", "lane change", -1);
        check($"why: overtake explains the lane change ({a})", a.Contains("lane change left ← Auto overtake: Preparing"));

        string b = w.Action(30, "t", "lane change", 1);
        check($"why: nothing recent: ETS2LA's own route ({b})", b.EndsWith("← ETS2LA's own route"));

        w.Claim(40, "Turn signal: left, 120 m before the junction");
        w.Claim(41, "Early signal: merge notice, right, 300 m");
        string c = w.Action(42, "t", "indicator", -1);
        check($"why: picks the reason on the same side ({c})", c.Contains("Turn signal: left"));

        w.Claim(50, "Lane guard: lane clear, change let through");
        w.Claim(50.5, "Blind spot hold: Braking for a gap. Vehicle on your right");
        string d = w.Action(51, "t", "lane change", 1);
        check($"why: guards that only react are never the cause ({d})", d.EndsWith("ETS2LA's own route"));

        string e = w.Action(52, "t", "braking", 0, "Blind spot hold");
        check($"why: our brake names its feature and reason ({e})", e.Contains("braking ← Blind spot hold: Braking for a gap"));
        string f = w.Action(53, "t", "braking", 0, "Cross traffic");
        check($"why: our brake without a note still names who ({f})", f.Contains("Cross traffic (no reason given)"));

        w.Claim(60, "Why: 00:00 lane change left ← x");
        check("why: its own lines are not reasons", !w.Action(61, "t", "lane change", -1).Contains("Why"));
        for (int i = 0; i < 20; i++) w.Action(70 + i, "t", "indicator", 1);
        check("why: keeps the last few", w.Lines.Count == WhyLog.Kept);

        // Numpad +: a file with what came before, finished a second later and named "manual".
        var cap = new Capture();
        Saved? saved = null;
        for (double t = 0; t < 20 && saved == null; t += 0.1)
        {
            if (Math.Abs(t - 10) < 0.05) cap.Note(t, "c", "manual", "you asked", after: 1);
            saved = cap.Add(t, t);
        }
        check($"save: named manual ({saved?.Kind})", saved?.Kind == "manual");
        double first = saved?.Frames.Length > 0 ? (double)saved.Frames[0] : -1, lastF = saved?.Frames.Length > 0 ? (double)saved.Frames[^1] : -1;
        check($"save: holds the seconds before ({first:F1}..{lastF:F1})", first <= 5.05 && lastF is >= 10.9 and <= 11.3);
    }
}
