using System.Diagnostics;

namespace FsdAwareness;

/// <summary>
///  Notices when all of ETS2LA stood still for a moment: no steering, no picture, nothing sent to the page. On 23 Dec that was
///  .NET clearing up 5 GB of memory, most of it ETS2LA's map: 6 and 10 s in which no plugin could do anything. A line in the
///  diary says how long it was and whether it was that, so nobody has to guess which plugin did it.
/// </summary>
public sealed class StoodStill
{
    public const double Beat = 0.1, Long = 0.7;     // s
    private volatile object? run;
    private readonly Action<string> tell;

    public StoodStill(Action<string> tell) => this.tell = tell;

    public void Start()
    {
        object me = run = new object();
        new Thread(() =>
        {
            var clock = Stopwatch.StartNew();
            double last = 0;
            TimeSpan cleared = GC.GetTotalPauseDuration();
            int full = GC.CollectionCount(2);
            while (ReferenceEquals(run, me))
            {
                Thread.Sleep((int)(Beat * 1000));
                double now = clock.Elapsed.TotalSeconds, late = now - last - Beat;
                last = now;
                if (late < Long) { if (late < 0.05) (cleared, full) = (GC.GetTotalPauseDuration(), GC.CollectionCount(2)); continue; }
                var memory = GC.GetGCMemoryInfo();
                if (Line(late, (GC.GetTotalPauseDuration() - cleared).TotalSeconds, GC.CollectionCount(2) - full, memory.HeapSizeBytes / 1e9, memory.TotalAvailableMemoryBytes > 0 ? 100.0 * memory.MemoryLoadBytes / memory.TotalAvailableMemoryBytes : 0) is { } line) tell(line);
                (cleared, full) = (GC.GetTotalPauseDuration(), GC.CollectionCount(2));
            }
        }) { IsBackground = true, Priority = ThreadPriority.AboveNormal, Name = "FSD Awareness: stood still" }.Start();
    }

    public void Stop() => run = null;

    /// <param name="late">How long this thread was kept waiting, s.</param>
    /// <param name="cleared">How much of that .NET had everything stopped to clear memory, s.</param>
    public static string? Line(double late, double cleared, int full, double heap, double used)
    {
        if (late < Long || late > 120) return null;        // the PC was asleep
        string why = cleared > late * 0.5 ? $"{Math.Min(cleared, late):F1} s of it .NET clearing memory{(full > 0 ? " (all of it)" : "")}" : $"not .NET clearing memory ({cleared:F1} s): the PC had no time for it";
        return FormattableString.Invariant($"ETS2LA stood still for {late:F1} s, every plugin with it: {why}; {heap:F1} GB in use, PC memory {used:F0} % full");
    }
}
