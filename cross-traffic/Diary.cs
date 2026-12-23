using System.Collections.Concurrent;
using System.Numerics;

using BlindSpotBeeper;

using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.State;
using PathLib;

namespace CrossTraffic;

/// <summary>What Cross Traffic saw and did on one tick.</summary>
public readonly record struct Seen(Self Me, Hit? Hit, LanePath? Lane);

/// <summary>
///  What the assistants did and why, a line each, in one small text file. ETS2LA starts its own log afresh each time it
///  starts; this one is still there after a restart. Nothing else is kept: no pictures, no recordings.
/// </summary>
public sealed class Diary
{
    /// <summary>What the warning is about (vehicle, where, light), set by the plugin each tick.</summary>
    public string WarnWhy { get; set; } = "";

    public static readonly string Folder = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "CrossTrafficEvents");

    private readonly Impact impact = new();
    private readonly ConcurrentQueue<string> inbox = new();
    private readonly HashSet<string> on = new();
    private (int Lane, int Target) planned;
    private double lastCrash = -100, ourBrakeAt = -10, crawlSince = -1;
    private string day = "";

    /// <summary>A line from one of the other assistants. May come from any thread.</summary>
    public void Heard(string text) => inbox.Enqueue(text);

    public void Tick(double now, GameTelemetryData data, List<Unit> rig, Hit? threat, PlannedPathData? path,
                     float brake, string why, string[] panel, IEnumerable<Body> bodies)
    {
        string clock = DateTime.Now.ToString("HH:mm:ss.f");
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        while (inbox.TryDequeue(out var line)) Put(clock, line);

        string? hit = impact.Check(now, Damage(data), rig.Count - 1, speed, rig[0].Origin, out _, MathF.Max(data.truckFloat.gameBrake, brake));
        if (hit != null)
        {
            Put(clock, $"[crash] {hit}");
            if (now - lastCrash > 10) Logger.Info($"Cross traffic: {hit}");
            lastCrash = now;
        }

        // Each of these counts when it starts, so a brake that follows a warning is noted too.
        Edge(now, clock, "brake", brake > 0.05f, why);
        Edge(now, clock, "warning", threat != null && panel.Any(p => p.StartsWith("COLLISION RISK")),
             "collision warning" + WarnWhy);
        string? oncoming = panel.FirstOrDefault(p => p.StartsWith("ONCOMING"));
        Edge(now, clock, "oncoming", oncoming != null, oncoming ?? "");
        // You braking hard is worth a look: something wanted it and none of us did it.
        // With the assists on the game shows our own brake as yours: not while we brake, or just did.
        if (brake > 0.05f) ourBrakeAt = now;
        Edge(now, clock, "your brake", data.truckFloat.userBrake > 0.4f && speed > 8f && now - ourBrakeAt > 0.5, $"you braked at {speed * 3.6f:F0} km/h");
        Edge(now, clock, "lanekeep", panel.Any(p => p.StartsWith("LANE KEEP") || p.StartsWith("STEER YOURSELF")),
             panel.FirstOrDefault(p => p.StartsWith("LANE KEEP") || p.StartsWith("STEER YOURSELF")) ?? "");
        Edge(now, clock, "limiter", panel.Any(p => p.StartsWith("STEERING LIMITER")),
             panel.FirstOrDefault(p => p.StartsWith("STEERING LIMITER")) ?? "");
        Edge(now, clock, "wrongside", panel.Any(p => p.Contains("WRONG SIDE")),
             panel.FirstOrDefault(p => p.Contains("WRONG SIDE")) ?? "");
        Edge(now, clock, "recovery", panel.Any(p => p.StartsWith("SPUN") || p.StartsWith("CRASH:") || p.StartsWith("STOPPED AFTER")),
             panel.FirstOrDefault(p => p.StartsWith("SPUN") || p.StartsWith("CRASH:") || p.StartsWith("STOPPED AFTER")) ?? "");
        // Held at a crawl with nothing ahead: something capped the speed, worth seeing what.
        bool clearAhead = !bodies.Any(b => rig[0].ToLocal(b.Position) is { Along: > 0f and < 80f, Side: > -2.5f and < 2.5f });
        if (!(ApplicationState.Current.EnableAssists && speed is > 15f / 3.6f and < 25f / 3.6f && clearAhead)) crawlSince = -1;
        else if (crawlSince < 0) crawlSince = now;
        Edge(now, clock, "crawl", crawlSince >= 0 && now - crawlSince > 15,
             $"held at {speed * 3.6f:F0} km/h for 15 s with nothing ahead");
        Edge(now, clock, "barrier", BarrierAhead(rig[0]), "barrier ahead");
        Edge(now, clock, "indicator", blinker != 0 && speed > 30f / 3.6f,
             $"indicator {(blinker < 0 ? "left" : "right")} at {speed * 3.6f:F0} km/h");

        try
        {
            var items = path?.PlannedPath.Take(4).ToArray();
            var next = items is { Length: > 0 } ? (items[0].laneIndex, items[0].targetLaneIndex) : default;
            if (next != planned && next.Item2 != 0)
            {
                var change = Geometry.Change(items![0].laneIndex, items[0].targetLaneIndex, (int)items[0].direction);
                Put(clock, "[lane] " + $"planned lane change, {change.Lanes} to the {(change.Side < 0 ? "left" : "right")}, " +
                                         $"lane {next.Item1} to {next.Item2}");
            }
            planned = next;
        }
        catch { } // the path can change under us
    }

    /// <summary>The game was paused or the plugin is stopping: what comes next is unrelated.</summary>
    public void Reset() => impact.Reset();

    private void Edge(double now, string clock, string kind, bool active, string what)
    {
        if (!active) on.Remove(kind);
        else if (on.Add(kind)) Put(clock, $"[{kind}] {what}");
    }

    private void Put(string clock, string line)
    {
        try
        {
            string today = DateTime.Now.ToString("yyyy-MM-dd");
            if (today != day) DiaryFile.Add(Folder, $"---- {today} ----");
            day = today;
            DiaryFile.Add(Folder, $"{clock} {line}");
        }
        catch { } // a full disk is no reason to stop driving
    }

    // A barrier within 60 m, about in the truck's way.
    private static bool BarrierAhead(Unit truck)
    {
        foreach (var s in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? Array.Empty<ETS2LA.Game.SDK.Semaphore>())
        {
            if (s.position == Vector3.Zero || s.type.ToString() != "GATE") continue;
            Vector3 at = s.GetWorldCoordinates();
            var (ahead, right) = truck.ToLocal(at);
            if (MathF.Abs(at.Y - truck.Origin.Y) < 10f && ahead is > 0f and < 60f && MathF.Abs(right) < 8f) return true;
        }
        return false;
    }

    // Truck and trailers together: a side swipe often only marks the trailer.
    internal static float Damage(GameTelemetryData data)
    {
        var truck = data.truckFloat;
        float total = truck.wearEngine + truck.wearTransmission + truck.wearCabin + truck.wearChassis + truck.wearWheels;
        foreach (var trailer in data.trailers)
            if (trailer.comBool.attached)
                total += trailer.comFloat.cargoDamage + trailer.comFloat.wearChassis + trailer.comFloat.wearWheels + trailer.comFloat.wearBody;
        return total;
    }
}
