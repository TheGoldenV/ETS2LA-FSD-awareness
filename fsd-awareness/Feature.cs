using System.Diagnostics;
using ETS2LA.Logging;
using ETS2LA.Shared;

namespace FsdAwareness;

/// <summary>
///  One part of FSD Awareness. Looks like an ETS2LA plugin to the code inside it, but ETS2LA does
///  not see it: the FSD Awareness plugin starts and stops it from its own settings.
/// </summary>
public abstract class Feature
{
    public abstract PluginInformation Info { get; }
    public virtual float TickRate => 10f;

    private volatile bool running;
    private Thread? loop;

    public bool Running => running;

    /// <summary>Processor time its thread has had, ms.</summary>
    public double Used { get; private set; }

    public virtual void Tick() { }

    /// <summary>Its tick has failed ten times in a row: let go of whatever it holds. The game keeps the last steering and pedal it was sent.</summary>
    protected virtual void Failing() { }

    /// <summary>Starts ticking. Each feature has its own thread, as ETS2LA gives each plugin.</summary>
    public virtual void OnEnable()
    {
        if (running) return;
        running = true;
        loop = new Thread(Run) { IsBackground = true, Name = $"FSD Awareness: {Info.Name}" };
        loop.Start();
    }

    /// <summary>Stops ticking (the next tick does not start).</summary>
    public virtual void OnDisable() => running = false;

    /// <summary>Stops ticking and waits for a tick under way to finish. Not from the feature's own thread.</summary>
    internal void Halt()
    {
        running = false;
        var thread = loop;
        if (thread != null && thread != Thread.CurrentThread) thread.Join(3000);
        loop = null;
    }

    private void Run()
    {
        var clock = Stopwatch.StartNew();
        double nextLog = 0, usedAt = 0;
        int failed = 0;
        while (running)
        {
            double start = clock.Elapsed.TotalMilliseconds;
            try { Tick(); failed = 0; }
            catch (Exception e)
            {
                if (++failed == 10) try { Failing(); } catch { }
                // At most one line every 5 s per feature: a broken tick repeats 30 times a second.
                if (start >= nextLog)
                {
                    Logger.Error($"FSD Awareness: {Info.Name}: {e.Message}");
                    nextLog = start + 5000;
                }
            }
            if (start - usedAt > 2000) (usedAt, Used) = (start, PcLoad.ThreadTime());
            double wait = 1000.0 / MathF.Max(TickRate, 0.5f) - (clock.Elapsed.TotalMilliseconds - start);
            if (wait >= 1) Thread.Sleep((int)wait);
        }
    }
}
