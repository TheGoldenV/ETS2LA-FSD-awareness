using System.Numerics;
using CrossTraffic;

static class RecorderTests
{
    public static void Run(Action<string, bool> check)
    {
        // Frames four a second, labelled with their own time.
        var c = new Capture();
        Saved? saved = null;
        double t = 0;
        void Until(double end) { for (; t < end; t += 0.25) saved ??= c.Add(t, t); }
        double First() => (double)saved!.Frames[0];
        double Last() => (double)saved!.Frames[^1];

        Until(30);
        check("rec: nothing happening, nothing written", saved == null);
        c.Note(30, "", "warning", "collision warning");
        Until(31);
        c.Note(31, "", "brake", "collision ahead");
        Until(34);
        c.Note(34, "", "crash", "crash: new damage");
        Until(50);
        check("rec: one file holds all three", saved!.Marks.Length == 3);
        check("rec: named and explained by the worst", saved.Kind == "crash" && saved.Why == "crash: new damage");
        check("rec: starts 8 s before the first", Math.Abs(First() - 22) < 0.5);
        check("rec: runs 6 s past the last", Math.Abs(Last() - 40) < 0.5);

        saved = null;
        c.Note(t, "", "lane", "first");
        double started = t;
        for (int i = 0; i < 20 && saved == null; i++) { Until(t + 3); if (saved == null) c.Note(t, "", "lane", "again"); }
        check("rec: constant alerts still end by 25 s", saved != null && Last() - started <= 25.5);

        saved = null;
        Until(t + 20);
        c.Note(t, "", "crash", "x");
        var flushed = c.Flush();
        check("rec: pausing writes what there is", flushed != null && flushed.Marks.Length == 1 && c.Flush() == null);

        c = new Capture();
        saved = null;
        c.Add(100, 100.0);
        c.Note(100, "", "brake", "x");
        var early = c.Add(130, 130.0);
        check("rec: a long break ends the file with only the old frames", early != null && early.Frames.Length == 1);

        c = new Capture();
        c.Hear(1, "", "old line");
        for (double x = 1; x < 20; x += 0.25) c.Add(x, x);
        c.Hear(20, "", "Lane guard: holding");
        c.Note(20, "", "lane", "y");
        var said = c.Flush()!.Heard;
        check("rec: assistants' recent lines go in, old ones do not", said.Length == 1 && said[0].What == "Lane guard: holding");

        string? Drive(params (float Damage, int Trailers, float Speed, float Z)[] steps)
        {
            var impact = new Impact();
            string? found = null;
            for (int i = 0; i < steps.Length; i++)
                found ??= impact.Check(i * 0.3, steps[i].Damage, steps[i].Trailers, steps[i].Speed, new Vector3(0, 0, steps[i].Z), out _);
            return found;
        }
        check("hit: new damage", Drive((0.02f, 1, 20, 0), (0.025f, 1, 20, 6))?.Contains("damage") == true);
        check("hit: ordinary wear is not", Drive((0.02f, 1, 20, 0), (0.020001f, 1, 20, 6)) == null);
        check("hit: coupling a damaged trailer is not", Drive((0.02f, 0, 1, 0), (0.2f, 1, 1, 0)) == null);
        check("hit: sudden stop", Drive((0, 1, 20, 0), (0, 1, 8, 4))?.Contains("km/h") == true);
        check("hit: hard braking is not", Drive((0, 1, 25, 0), (0, 1, 22.6f, 7), (0, 1, 20.2f, 13)) == null);
        check("hit: being put elsewhere is not", Drive((0, 1, 25, 0), (0.1f, 1, 0, 500)) == null);
    }
}
