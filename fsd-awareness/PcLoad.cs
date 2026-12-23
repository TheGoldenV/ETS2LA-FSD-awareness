using System.Diagnostics;
using System.Runtime.InteropServices;

namespace FsdAwareness;

/// <summary>
///  How busy the PC is, and who with: the game, ETS2LA and all its plugins, and our own threads. One line in the diary every
///  five minutes, so "the PC is slower" can be looked up instead of guessed at (23 Dec: nothing in the logs could tell).
/// </summary>
public sealed class PcLoad
{
    private const double Every = 300;       // s
    [DllImport("kernel32.dll")] private static extern bool GetSystemTimes(out long idle, out long kernel, out long user);
    [DllImport("kernel32.dll")] private static extern IntPtr GetCurrentThread();
    [DllImport("kernel32.dll")] private static extern bool GetThreadTimes(IntPtr thread, out long made, out long ended, out long kernel, out long user);

    /// <summary>Processor time the calling thread has had so far, ms.</summary>
    public static double ThreadTime() =>
        GetThreadTimes(GetCurrentThread(), out _, out _, out long kernel, out long user) ? (kernel + user) / 10000.0 : 0;

    private readonly record struct Point(double At, long Idle, long Total, double Game, double Here, Dictionary<string, double> Parts);
    private Point? from;
    private double lookedAt = -100;

    /// <param name="parts">Each running feature and the processor time of its thread, ms.</param>
    /// <param name="drawing">What one frame of our picture costs, ms.</param>
    /// <returns>A line for the diary, every five minutes.</returns>
    public string? Step(double now, IEnumerable<(string Name, double Ms)> parts, float drawing)
    {
        if (now - lookedAt < (from == null ? 5 : Every)) return null;
        lookedAt = now;
        try
        {
            if (!GetSystemTimes(out long idle, out long kernel, out long user)) return null;
            double game = 0;
            foreach (var p in Process.GetProcessesByName("eurotrucks2")) using (p) game += p.TotalProcessorTime.TotalMilliseconds;
            using var self = Process.GetCurrentProcess();
            var here = new Point(now, idle, kernel + user, game, self.TotalProcessorTime.TotalMilliseconds,
                parts.GroupBy(p => p.Name).ToDictionary(g => g.Key, g => g.Sum(p => p.Ms)));       // the kernel time holds the idle time as well
            var was = from;
            from = here;
            return was is { } w ? Line(w, here, drawing) : null;
        }
        catch { return null; } // only for the diary
    }

    private static string? Line(Point a, Point b, float drawing)
    {
        double all = (b.Total - a.Total) / 10000.0;       // ms over all cores
        if (all <= 0) return null;
        double Share(double ms) => 100 * Math.Max(ms, 0) / all;
        var ours = b.Parts.Select(p => (Name: p.Key, Ms: Math.Max(p.Value - a.Parts.GetValueOrDefault(p.Key), 0))).OrderByDescending(p => p.Ms).ToList();
        return $"Load over {(b.At - a.At) / 60:F0} min: PC {100 - Share((b.Idle - a.Idle) / 10000.0):F0} % busy, game {Share(b.Game - a.Game):F0} %, ETS2LA with all plugins {Share(b.Here - a.Here):F1} %, "
               + $"of that FSD Awareness {Share(ours.Sum(p => p.Ms)):F1} % ({string.Join(", ", ours.Take(3).Select(p => $"{p.Name} {Share(p.Ms):F1}"))}); road picture {drawing:F1} ms a frame";
    }
}
