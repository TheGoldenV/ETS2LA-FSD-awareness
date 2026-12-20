using System.Collections.Concurrent;
using System.Numerics;
using System.Text.Json;

using BlindSpotBeeper;

using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.State;
using PathLib;

namespace CrossTraffic;

/// <summary>What Cross Traffic saw and did on one tick.</summary>
public readonly record struct Seen(Self Me, Hit? Hit, LanePath? Lane);

/// <summary>
///  Writes the seconds before and after a warning, a brake, a lane change or a crash to a file,
///  so what happened can be looked at afterwards.
/// </summary>
public class Recorder
{
    /// <summary>What the warning is about (vehicle, where, light), set by the plugin each tick.</summary>
    public string WarnWhy { get; set; } = "";

    private const int KeepCrashes = 60, KeepOthers = 150, KeepTagged = 300;

    public static readonly string Folder = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "CrossTrafficEvents");

    private readonly Capture capture = new();
    private readonly Impact impact = new();
    private readonly ConcurrentQueue<string> inbox = new();
    private readonly HashSet<string> on = new();
    private (int Lane, int Target) planned;
    private double lastFrame, lastCrash = -100;
    private LanePath? lane;

    /// <summary>A line from one of the other assistants. May come from any thread.</summary>
    public void Heard(string text) => inbox.Enqueue(text);

    private volatile string? saveAsked;
    private (double T, string Kind)? lastTag;

    /// <summary>You asked for the last moments (numpad +). May come from any thread.</summary>
    public void SaveNow(string why) => saveAsked = why;

    public void Tick(double now, GameTelemetryData data, List<Unit> rig, Seen seen, PlannedPathData? path,
                     float brake, float creep, string why, string[] panel, IEnumerable<Body> bodies)
    {
        string clock = DateTime.Now.ToString("HH:mm:ss.f");
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        while (inbox.TryDequeue(out var line))
        {
            capture.Hear(now, clock, line);
            Diary(clock, line);
        }
        if (Interlocked.Exchange(ref saveAsked, null) is { } asked)
        {
            // The frames before are already held (Capture.Before); finish a second after.
            // "steering|you flagged steering (numpad -)": the file is named after the kind.
            string kind = asked.Contains('|') ? $"manual-{asked[..asked.IndexOf('|')]}" : "manual";
            string what = asked.Contains('|') ? asked[(asked.IndexOf('|') + 1)..] : asked;
            if (lastTag is { } was && now - was.T < Saved.Corrected && was.Kind != kind)
                what += $" (replaces {was.Kind[(was.Kind.IndexOf('-') + 1)..]} pressed {now - was.T:F1} s before)";
            lastTag = (now, kind);
            Diary(clock, $"[{kind}] {what}");
            if (!capture.Pending) lane = seen.Lane;
            capture.Note(now, clock, kind, what, after: Saved.Corrected); // open long enough for a correcting press
        }

        float damage = Damage(data);
        string? hit = impact.Check(now, damage, rig.Count - 1, speed, rig[0].Origin, out bool moved);
        if (moved)
        {
            Flush();
            capture.Clear();
        }
        if (hit != null)
        {
            Note(now, clock, "crash", hit, seen.Lane);
            if (now - lastCrash > 10)
            {
                Logger.Info($"Cross traffic: {hit}, recording it");
                NotificationHandler.Current.SendNotification(new Notification
                {
                    Id = "CrossTraffic.Crash",
                    Title = "Hit recorded",
                    Content = "Saving the seconds around it",
                    CloseAfter = 3,
                });
            }
            lastCrash = now;
        }

        // Each of these counts when it starts, so a brake that follows a warning is noted too.
        Edge(now, clock, "brake", brake > 0.05f, why, seen.Lane);
        Edge(now, clock, "warning", seen.Hit != null && panel.Any(p => p.StartsWith("COLLISION RISK")),
             "collision warning" + WarnWhy, seen.Lane);
        string? oncoming = panel.FirstOrDefault(p => p.StartsWith("ONCOMING"));
        Edge(now, clock, "oncoming", oncoming != null, oncoming ?? "", seen.Lane);
        // You braking hard is worth a look: something wanted it and none of us did it.
        // With the assists on the game shows our own brake as yours: not while we brake, or just did.
        if (brake > 0.05f) ourBrakeAt = now;
        Edge(now, clock, "your brake", data.truckFloat.userBrake > 0.4f && speed > 8f && now - ourBrakeAt > 0.5, $"you braked at {speed * 3.6f:F0} km/h", seen.Lane);
        Edge(now, clock, "lanekeep", panel.Any(p => p.StartsWith("LANE KEEP") || p.StartsWith("STEER YOURSELF")),
             panel.FirstOrDefault(p => p.StartsWith("LANE KEEP") || p.StartsWith("STEER YOURSELF")) ?? "", seen.Lane);
        Edge(now, clock, "limiter", panel.Any(p => p.StartsWith("STEERING LIMITER")),
             panel.FirstOrDefault(p => p.StartsWith("STEERING LIMITER")) ?? "", seen.Lane);
        Edge(now, clock, "wrongside", panel.Any(p => p.Contains("WRONG SIDE")),
             panel.FirstOrDefault(p => p.Contains("WRONG SIDE")) ?? "", seen.Lane);
        Edge(now, clock, "recovery", panel.Any(p => p.StartsWith("SPUN") || p.StartsWith("CRASH:") || p.StartsWith("STOPPED AFTER")),
             panel.FirstOrDefault(p => p.StartsWith("SPUN") || p.StartsWith("CRASH:") || p.StartsWith("STOPPED AFTER")) ?? "", seen.Lane);
        // Held at a crawl with nothing ahead: something capped the speed, worth seeing what.
        bool clearAhead = !bodies.Any(b => rig[0].ToLocal(b.Position) is { Along: > 0f and < 80f, Side: > -2.5f and < 2.5f });
        if (!(ApplicationState.Current.EnableAssists && speed is > 15f / 3.6f and < 25f / 3.6f && clearAhead)) crawlSince = -1;
        else if (crawlSince < 0) crawlSince = now;
        Edge(now, clock, "crawl", crawlSince >= 0 && now - crawlSince > 15,
             $"held at {speed * 3.6f:F0} km/h for 15 s with nothing ahead", seen.Lane);
        Edge(now, clock, "barrier", Signals(rig[0]).Any(s => s.Type == "GATE" && s.Ahead is > 0f and < 60f && MathF.Abs(s.Right) < 8f),
             "barrier ahead", seen.Lane);
        Edge(now, clock, "indicator", blinker != 0 && speed > 30f / 3.6f,
             $"indicator {(blinker < 0 ? "left" : "right")} at {speed * 3.6f:F0} km/h", seen.Lane);

        int[][]? plan = null;
        try
        {
            var items = path?.PlannedPath.Take(4).ToArray();
            plan = items?.Select(i => new[] { i.laneIndex, i.targetLaneIndex, (int)i.direction, i.allowedToLaneChange ? 1 : 0 }).ToArray();
            var next = items is { Length: > 0 } ? (items[0].laneIndex, items[0].targetLaneIndex) : default;
            if (next != planned && next.Item2 != 0)
            {
                var change = Geometry.Change(items![0].laneIndex, items[0].targetLaneIndex, (int)items[0].direction);
                Note(now, clock, "lane", $"planned lane change, {change.Lanes} to the {(change.Side < 0 ? "left" : "right")}, " +
                                         $"lane {next.Item1} to {next.Item2}", seen.Lane);
            }
            planned = next;
        }
        catch { } // the path can change under us

        if (now - lastFrame < 0.19) return;
        lastFrame = now;
        var me = seen.Me;
        var truck = data.truckFloat;
        Write(capture.Add(now, new
        {
            t = Math.Round(now, 2),
            clock,
            plan,
            me = new { at = Flat(me.Front), y = R(me.Front.Y), forward = Flat(me.Forward), speed = R(me.Speed), turn = R(me.TurnRate), blinker },
            you = new { steer = R(truck.userSteer), throttle = R(truck.userThrottle), brake = R(truck.userBrake), yours = R(Rig.YourThrottle(data)) },
            game = new { steer = R(truck.gameSteer), throttle = R(truck.gameThrottle), brake = R(truck.gameBrake) },
            assists = ApplicationState.Current.EnableAssists,
            limit = R(truck.speedLimit),                       // m/s, 0 = none
            set = R(ApplicationState.Current.DesiredSpeed),     // cruise speed, m/s
            mode = ApplicationState.Current.DrivingMode.ToString(),
            ourBrake = R(brake),
            creep = R(creep),
            // Is the lane next to you taken, as the blind spot assistants judge it: [left, right].
            beside = new[] { Rig.Occupied(rig, speed, -1), Rig.Occupied(rig, speed, 1) },
            damage = Math.Round(damage, 4),
            signs = Signals(rig[0]),
            panel,
            hit = seen.Hit is { } h ? new { id = h.Id, seconds = R(h.Seconds), closing = R(h.Closing) } : null,
            vehicles = bodies.Where(b => Vector3.Distance(b.Position, me.Front) < 220f)
                .Select(b => new { id = b.Id, at = Flat(b.Position), y = R(b.Position.Y), velocity = Flat(b.Velocity), axis = Flat(b.Axis), length = R(b.Length) })
                .ToArray(),
        }));
    }

    /// <summary>Finishes the recording now rather than waiting for what comes next.</summary>
    public void Flush(bool wait = false)
    {
        Write(capture.Flush(), wait);
        impact.Reset();
    }

    private void Edge(double now, string clock, string kind, bool active, string what, LanePath? at)
    {
        if (!active) on.Remove(kind);
        else if (on.Add(kind)) Note(now, clock, kind, what, at);
    }

    // ETS2LA starts its log afresh each time it starts. This keeps ours, a file a day.
    private static void Diary(string clock, string line)
    {
        try
        {
            Directory.CreateDirectory(Folder);
            File.AppendAllText(Path.Combine(Folder, $"diary-{DateTime.Now:yyyyMMdd}.log"), $"{clock} {line}{Environment.NewLine}");
        }
        catch { } // a full disk is no reason to stop driving
    }

    private void Note(double now, string clock, string kind, string what, LanePath? at)
    {
        Diary(clock, $"[{kind}] {what}");
        if (!capture.Pending) lane = at;
        capture.Note(now, clock, kind, what);
    }

    // Arm: degrees the gate's own x axis points right of yours, to check where its arm reaches.
    private sealed record Signal(string Type, float Ahead, float Right, int State, float Left, float Arm);

    // Lights and barriers nearby, as the game lists them: where, and in what state.
    private static Signal[] Signals(Unit truck)
    {
        var found = new List<Signal>();
        foreach (var s in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? Array.Empty<ETS2LA.Game.SDK.Semaphore>())
        {
            if (s.position == Vector3.Zero) continue;
            Vector3 at = s.GetWorldCoordinates();
            var (ahead, right) = truck.ToLocal(at);
            if (!(MathF.Abs(at.Y - truck.Origin.Y) < 10f && ahead is > -10f and < 220f && MathF.Abs(right) < 30f)) continue;
                Vector3 x = Vector3.Transform(Vector3.UnitX, s.rotation);
                float tr = truck.Heading * MathF.Tau;
                var rightDir = new Vector2(MathF.Cos(tr), -MathF.Sin(tr));
                float arm = MathF.Atan2(x.X * rightDir.Y - x.Z * rightDir.X, x.X * rightDir.X + x.Z * rightDir.Y) * 180f / MathF.PI;
                found.Add(new Signal(s.type.ToString(), R(ahead), R(right), s.state, R(s.time_remaining), R(arm)));
        }
        return found.ToArray();
    }

    // Truck and trailers together: a side swipe often only marks the trailer.
    private double ourBrakeAt = -10, crawlSince = -1;

    internal static float Damage(GameTelemetryData data)
    {
        var truck = data.truckFloat;
        float total = truck.wearEngine + truck.wearTransmission + truck.wearCabin + truck.wearChassis + truck.wearWheels;
        foreach (var trailer in data.trailers)
            if (trailer.comBool.attached)
                total += trailer.comFloat.cargoDamage + trailer.comFloat.wearChassis + trailer.comFloat.wearWheels + trailer.comFloat.wearBody;
        return total;
    }

    /// <summary>The game's GPS route ahead (the purple line), saved with the green one to see where they part.</summary>
    public IReadOnlyList<System.Numerics.Vector3>? Gps { get; set; }

    private void Write(Saved? saved, bool wait = false)
    {
        if (saved == null) return;
        var points = lane?.Points.Select(p => new[] { R(p.X), R(p.Z) }).ToArray();
        var gpsPoints = Gps?.Select(p => new[] { R(p.X), R(p.Z) }).ToArray();
        string name = $"{DateTime.Now:yyyyMMdd-HHmmss}-{saved.Kind}";

        void Save()
        {
            try
            {
                string json = JsonSerializer.Serialize(new
                {
                    why = saved.Why,
                    events = saved.Marks,
                    said = saved.Heard,
                    myLane = points,
                    gps = gpsPoints,
                    frames = saved.Frames,
                }, new JsonSerializerOptions { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals });

                Directory.CreateDirectory(Folder);
                string file = Path.Combine(Folder, name + ".json");
                for (int i = 2; File.Exists(file); i++) file = Path.Combine(Folder, $"{name}{i}.json");
                File.WriteAllText(file, json);

                // Crashes are kept apart, so ordinary driving cannot push them out.
                var all = new DirectoryInfo(Folder).GetFiles("*.json").OrderByDescending(f => f.Name).ToList();
                // Your tagged ones too: 11 Dec's busy drive pushed the 12:56 ones out within hours.
                foreach (var old in all.Where(Crash).Skip(KeepCrashes)
                                       .Concat(all.Where(Tagged).Skip(KeepTagged))
                                       .Concat(all.Where(f => !Crash(f) && !Tagged(f)).Skip(KeepOthers)))
                    old.Delete();
                Logger.Info($"Cross traffic: recorded {Path.GetFileName(file)}");
            }
            catch (Exception ex) { Logger.Warn($"Cross traffic: could not record: {ex.Message}"); }
        }

        if (wait) Save();
        else Task.Run(Save);

        static bool Crash(FileInfo f) => f.Name.Contains("-crash");
        static bool Tagged(FileInfo f) => f.Name.Contains("-manual");
    }

    private static float R(float v) => MathF.Round(v, 2);
    private static float[] Flat(Vector3 v) => new[] { R(v.X), R(v.Z) };
}
