using System.Numerics;

namespace CrossTraffic;

/// <summary>Something that happened, on the same clock as the frames.</summary>
public sealed record Mark(double T, string Clock, string Kind, string What);

/// <summary>One finished recording.</summary>
public sealed record Saved(object[] Frames, Mark[] Marks, Mark[] Heard)
{
    private static readonly string[] Worst = { "manual", "crash", "brake", "warning" };

    public const double Corrected = 5; // a second tag key this soon after the first replaces it

    private Mark Main => Marks.MinBy(m => Array.IndexOf(Worst, m.Kind.StartsWith("manual") ? "manual" : m.Kind) is var i && i < 0 ? Worst.Length : i)!;

    /// <summary>
    ///  Your tags, a quick second press replacing the first (you pressed the wrong key, then the
    ///  right one). Tags further apart both stand.
    /// </summary>
    public static List<Mark> Tags(IEnumerable<Mark> marks)
    {
        var kept = new List<Mark>();
        foreach (var m in marks.Where(m => m.Kind.StartsWith("manual")).OrderBy(m => m.T))
        {
            if (kept.Count > 0 && m.T - kept[^1].T < Corrected) kept[^1] = m;
            else kept.Add(m);
        }
        return kept;
    }

    public string Kind => Tags(Marks) is { Count: > 0 } tags
        ? "manual" + string.Concat(tags.Select(t => t.Kind.Length > 6 ? t.Kind[6..] : "").Distinct().Select((k, i) => i == 0 ? k : "+" + k[1..]))
        : Main.Kind;
    public string Why => Tags(Marks) is { Count: > 0 } tags ? tags[^1].What : Main.What;
}

/// <summary>
///  Holds the last few seconds. Once something is marked it carries on for a while, so the file
///  shows how it ended too. Everything marked meanwhile goes in the same file.
/// </summary>
public sealed class Capture
{
    public const double Before = 8, After = 6, Longest = 25, Gap = 2;

    private readonly List<(double T, object Frame)> frames = new();
    private readonly List<Mark> marks = new(), heard = new();
    private double until, latest;

    public bool Pending => marks.Count > 0;

    /// <summary>Something worth a file.</summary>
    public void Note(double t, string clock, string kind, string what, double after = After)
    {
        if (!Pending) latest = t + Longest;
        until = Math.Min(Math.Max(Pending ? until : 0, t + after), latest);
        marks.Add(new Mark(t, clock, kind, what));
    }

    /// <summary>Context only: kept if a file is made around now.</summary>
    public void Hear(double t, string clock, string what) => heard.Add(new Mark(t, clock, "said", what));

    public Saved? Add(double t, object frame)
    {
        Saved? saved = null;
        // After a break the old frames belong to a different moment.
        if (frames.Count > 0 && t - frames[^1].T > Gap)
        {
            saved = Flush();
            frames.Clear();
        }
        frames.Add((t, frame));
        if (!Pending) Trim(t);
        else if (t >= until) saved = Take(t);
        return saved;
    }

    /// <summary>Finishes now: the game was paused or the plugin is stopping.</summary>
    public Saved? Flush() => Pending ? Take(frames.Count > 0 ? frames[^1].T : 0) : null;

    public void Clear()
    {
        frames.Clear();
        marks.Clear();
        heard.Clear();
    }

    private Saved Take(double t)
    {
        var saved = new Saved(frames.Select(f => f.Frame).ToArray(), marks.ToArray(), heard.ToArray());
        marks.Clear();
        Trim(t);
        return saved;
    }

    private void Trim(double t)
    {
        frames.RemoveAll(f => t - f.T > Before);
        heard.RemoveAll(m => t - m.T > Before);
    }
}

/// <summary>Notices a hit from new damage, or from losing speed faster than any brakes can.</summary>
public sealed class Impact
{
    private const double Step = 0.25;
    private const float Damage = 0.001f;    // 0.1 %; driving alone wears far slower than this
    private const float Brutal = 14f;       // m/s², lorries manage about 8

    private (double T, float Damage, int Trailers, float Speed, Vector3 At)? last;

    /// <param name="moved">You were put somewhere else, so what came before is unrelated.</param>
    public string? Check(double t, float damage, int trailers, float speed, Vector3 at, out bool moved)
    {
        moved = false;
        if (last is { } early && t - early.T < Step) return null;
        var before = last;
        last = (t, damage, trailers, speed, at);
        if (before is not { } was || t - was.T > 1) return null;

        if (Vector3.Distance(at, was.At) > 60f)
        {
            moved = true;
            return null;
        }
        float added = damage - was.Damage;
        // Coupling a damaged trailer is not a crash.
        if (trailers == was.Trailers && added > Damage) return $"crash: new damage, {added * 100:F1} %";
        if ((MathF.Abs(was.Speed) - MathF.Abs(speed)) / (float)(t - was.T) > Brutal)
            return $"crash: {MathF.Abs(was.Speed) * 3.6f:F0} to {MathF.Abs(speed) * 3.6f:F0} km/h at once";
        return null;
    }

    public void Reset() => last = null;
}
