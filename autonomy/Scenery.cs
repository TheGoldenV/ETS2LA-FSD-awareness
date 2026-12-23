using System.Collections.Concurrent;
using System.Diagnostics;
using System.Numerics;
using ETS2LA.Game;
using ETS2LA.Logging;

namespace Autonomy;

/// <summary>
///  Keeps everything solid around the truck in memory: one quiet background thread reads the map files as you drive.
///  The scene in Now is replaced as a whole, so any thread may read it. Other work with the map files goes through Ask,
///  as the loader is not made for two threads.
/// </summary>
public sealed class Scenery
{
    public const float Radius = 260f;     // m around its middle
    private const float Step = 60f;       // m to move before the next one

    /// <param name="Field">All of it.</param>
    /// <param name="Hard">Without the railings along the road: those are 0.2 to 0.4 m closer to the lane in here than they are in the game.</param>
    /// <param name="Rails">Only those.</param>
    /// <param name="At">Its middle, some way ahead of the truck.</param>
    public sealed record Scene(ObstacleField Field, ObstacleField Hard, ObstacleField Rails, Vector2 At, float Radius, int Objects)
    {
        /// <summary>The lanes the game's traffic takes through places built by hand.</summary>
        public RealWay[] Ways { get; init; } = Array.Empty<RealWay>();

        /// <summary>Everything within this many metres of a place is in it.</summary>
        public bool Covers(Vector2 place, float metres) => Vector2.Distance(place, At) + metres <= Radius;
    }

    private readonly ConcurrentQueue<Action<SceneLoader, SceneFiles>> jobs = new();
    private readonly AutoResetEvent wake = new(false);
    private volatile Scene? scene;
    private volatile Tuple<Vector2, Installation>? want;
    private volatile object? run;        // each start has its own: one that is slow to end must not go on as the next
    private volatile string status = "Waiting for the game";
    private Thread? thread;

    public Scene? Now => scene;
    /// <summary>The same for the parts that have no scenery of their own; null while there is none.</summary>
    public static Scene? Latest => latest;
    private static volatile Scene? latest;
    public string Status => status;
    /// <summary>What the map files belong to, for saved indexes. Null until they are open.</summary>
    public string? Stamp { get; private set; }

    public void Start()
    {
        if (run != null) return;
        object me = run = new object();
        thread = new Thread(() => Work(me)) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "FSD Awareness: scenery" };
        thread.Start();
    }

    public void Stop()
    {
        run = null;
        wake.Set();
        thread?.Join(3000);
        scene = latest = null;
        Walls.Now = Walls.None;
        want = null;
        jobs.Clear();
    }

    /// <summary>Call every tick: where the truck is, and how it moves (m/s).</summary>
    public void Follow(Vector2 truck, Vector2 velocity, Installation game)
    {
        Vector2 middle = truck + velocity * 5f;       // m/s for 5 s: more ahead than behind
        if (Vector2.Distance(middle, truck) > Radius * 0.55f) middle = truck + Vector2.Normalize(velocity) * Radius * 0.55f;
        if (want is { } last && ReferenceEquals(last.Item2, game) && Vector2.Distance(last.Item1, middle) < Step) return;
        want = Tuple.Create(middle, game);
        wake.Set();
    }

    /// <summary>Something that needs the map files, run on the background thread when it has time.</summary>
    public void Ask(Action<SceneLoader, SceneFiles> job) { jobs.Enqueue(job); wake.Set(); }

    private void Work(object me)
    {
        SceneFiles? files = null;
        SceneLoader? loader = null;
        Installation? of = null;
        Tuple<Vector2, Installation>? done = null;
        double failedAt = -1e9;
        int told = 0;
        try
        {
            while (ReferenceEquals(run, me))
            {
                wake.WaitOne(1000);
                if (!ReferenceEquals(run, me)) break;
                if (want is not { } next) continue;
                // At the start everything wants the game's files at once: first what ETS2LA needs to drive.
                for (int i = 0; i < 150 && CrossTraffic.FileCaches.Filling && ReferenceEquals(run, me); i++) Thread.Sleep(100);
                if (!ReferenceEquals(next.Item2, of) || loader == null)
                {
                    if (ReferenceEquals(next.Item2, of) && Wheel.Time - failedAt < 60) continue;
                    try
                    {
                        status = "Opening the map files";
                        var clock = Stopwatch.StartNew();
                        files?.Dispose();
                        (of, loader, scene) = (next.Item2, null, null);
                        var mods = SceneFiles.Mods(of.GetLogFileContents());
                        string map = of.Type == GameType.AmericanTruckSimulator ? "usa" : "europe";
                        files = SceneFiles.Open(of.Path, mods);
                        loader = new SceneLoader(files, map);
                        Stamp = SpotIndex.Stamp(of.Version ?? "", map, mods);
                        Logger.Info($"Autonomy: map files open in {clock.ElapsedMilliseconds} ms: {files.Files} files, {mods.Count} mods, {loader.Known.Models} models, {loader.Known.Prefabs} junctions and yards"
                                    + (files.Problems.Count > 0 ? "; could not open " + string.Join(", ", files.Problems) : ""));
                    }
                    catch (Exception e)
                    {
                        failedAt = Wheel.Time;
                        status = "Map files not readable: no obstacle view";
                        Logger.Warn($"Autonomy: map files: {e.Message}");
                        continue;
                    }
                }
                if (!ReferenceEquals(want, done) && want is { } now)
                {
                    done = now;
                    try
                    {
                        var clock = Stopwatch.StartNew();
                        List<Column[]> hard = new(), rails = new();
                        List<Solid> walls = new();
                        foreach (var s in loader.Solids(now.Item1, Radius))
                        {
                            if (s.Loose) continue;
                            (s.Kind == "railing" ? rails : hard).Add(s.Columns);
                            if (Walls.Is(s)) walls.Add(s);
                        }
                        if (!ReferenceEquals(run, me)) break;
                        var parts = hard.Concat(rails).ToList();
                        scene = latest = new Scene(ObstacleField.Join(parts), ObstacleField.Join(hard), ObstacleField.Join(rails), now.Item1, Radius, parts.Count)
                        {
                            Ways = loader.Around(now.Item1, Radius).OfType<TruckLib.ScsMap.Trajectory>().Select(RealWay.Read).OfType<RealWay>().ToArray(),
                        };
                        Walls.Now = new Walls(walls);
                        status = $"{parts.Count} solid things around you";
                        loader.Forget(now.Item1);
                        if (clock.ElapsedMilliseconds > 3000) Logger.Info($"Autonomy: {parts.Count} objects took {clock.ElapsedMilliseconds} ms");
                    }
                    catch (Exception e)
                    {
                        Walls.Now = Walls.None;
                        scene = latest = null;       // better nothing than something old
                        status = "Could not read the surroundings";
                        Logger.Warn($"Autonomy: surroundings: {e.Message}");
                    }
                    for (; told < loader.Problems.Count; told++) Logger.Info($"Autonomy: {loader.Problems[told]}");
                }
                else if (jobs.TryDequeue(out var job))
                {
                    try { job(loader, files!); }
                    catch (Exception e) { Logger.Warn($"Autonomy: {e.Message}"); }
                    if (!jobs.IsEmpty) wake.Set();
                }
                if (!jobs.IsEmpty) wake.Set();
            }
        }
        finally { files?.Dispose(); }
    }
}
