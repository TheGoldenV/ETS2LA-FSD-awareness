using System.Diagnostics;
using System.Numerics;
using BlindSpotBeeper;
using CrossTraffic;
using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Game.Output;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Overlay;
using ETS2LA.Shared;
using ETS2LA.State;
using Hexa.NET.ImGui;

namespace Autonomy;

/// <summary>
///  Sees what stands beside the road (from the game's own collision shapes), takes the whole rig past it where the route does
///  not, knows how big the load is, and gets you onto the delivery mark. Steers only through Wheel, brakes only through Wish.
/// </summary>
public class PilotPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.autonomy",
        Name = "Autonomy (virtual lidar, tight spots, destinations)",
        Description = "Experimental. Reads every booth, pole, wall and barrier around you from the game's own files, steers the whole rig past them " +
                      "where the route runs too close, makes room for oversized loads, and drives to the delivery mark.",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
    };

    public override float TickRate => 20f;

    private static readonly Vector4 White = new(0.9f, 0.9f, 0.9f, 1f), Green = new(0.3f, 0.95f, 0.45f, 1f), Amber = new(1f, 0.75f, 0.2f, 1f), Red = new(1f, 0.3f, 0.25f, 1f), Grey = new(0.6f, 0.6f, 0.6f, 1f);
    private readonly record struct Line(string Text, Vector4 Colour);
    private volatile Line[]? panel;
    private readonly WindowDefinition window = new() { Title = "Autonomy", Width = 380, Height = 210, X = 440, Y = 700, Alpha = 0.85f };

    private readonly ControlChannelDefinition steerChannel = new() { Id = "Autonomy.Steer", Timeout = 0.15f };
    private readonly ControlChannelDefinition enterKey = new() { Id = "Autonomy.Activate", Timeout = 0.5f };
    private readonly ControlChannelDefinition hazardKey = new() { Id = "Autonomy.Hazard", Timeout = 0.5f };
    private readonly ControlChannelDefinition flashKey = new() { Id = "Autonomy.Flash", Timeout = 0.3f };
    private readonly ControlChannelDefinition hornKey = new() { Id = "Autonomy.Horn", Timeout = 0.3f };

    private readonly Scenery scenery = new();
    private readonly ArrivalDuty arrival;
    private readonly FitDrive drive = new();
    private readonly BackOut backOut = new();
    private (Vector3[] Line, Vector2 At, double Time) lastRoute = (Array.Empty<Vector3>(), default, -100);
    private SceneTrust sceneTrust = new();
    private readonly Trust trust = new();
    private readonly Courtesy courtesy = new();
    private readonly GreenWave wave = new();
    private readonly LightPicker lights = new();

    public PilotPlugin() => arrival = new ArrivalDuty(scenery);

    // What the planning thread works from, and what it made of it.
    private sealed record Job(double Time, Vector3[] Path, RigModel Rig, RigPose[] Poses, Scenery.Scene Scene, Box[] Standing, float Speed, float Curvature, float Top, float Left, float Right);
    private sealed record Made(double Time, FitPlan Fit, RigModel Rig, double Took, Low? Bridge)
    {
        public TightPlan Plan => Fit.Plan;
    }
    private volatile Job? job;
    private volatile Made? made;
    private readonly AutoResetEvent work = new(false);
    private Thread? planner;
    private volatile bool planning;

    private volatile LoadBox[] boxes = Array.Empty<LoadBox>();
    private string boxesFor = "";
    private LoadSize? sizes;
    private string loadLine = "";
    private double loadToldUntil = -100;

    private bool steering, braked, arrivalDrove;
    private int brakedFor;
    private double steeredAt = -100, quietSince, lastView = -100, hazardAt = -100, flashUntil = -100, hornUntil = -100, bridgeAt = -100, waveToldAt = -100, soundAt = -100;
    private float lastDamage = -1;
    private double hitAt = -100, benched = -100;
    private string arrivalTold = "";
    private bool flashing, horning;

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        OverlayHandler.Current.RegisterWindow(window, Render);
        scenery.Start();
        planning = true;
        planner = new Thread(PlanLoop) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "FSD Awareness: tight fit" };
        planner.Start();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        LetGo(Wheel.Time);
        planning = false;
        work.Set();
        planner?.Join(2000);
        scenery.Stop();
        arrival.Reset();
        OverlayHandler.Current.UnregisterWindow(window);
        Events.Current.Publish("Autonomy.View", new View());
        (panel, made, job) = (null, null, null);
        Wish.Now = Wish.None;
        BackOrder.Now = null;
        Walls.Doubted = false;
        // They read from the archives that are closed now.
        lock (courtesy) sizes = null;
        (boxesFor, boxes) = ("", Array.Empty<LoadBox>());
    }

    protected override void Failing() { Wish.Now = Wish.None; BackOrder.Now = null; LetGo(Wheel.Time); }

    public override void Tick()
    {
        double now = Wheel.Time;
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        var game = ApplicationState.Current.RunningGame;
        if (!data.sdkActive || game == null) { LetGo(now); panel = null; return; }
        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { LetGo(now); panel = null; return; }

        Facts facts = Facts.Now;
        bool told = facts.Fresh(now);
        float speed = Rig.Speed(data);
        Unit truck = rig[0];
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector2(-MathF.Sin(angle), -MathF.Cos(angle));
        var origin = new Vector2(truck.Origin.X, truck.Origin.Z);
        Vector2 nose = origin + forward * truck.Front;
        Vector3 front = new(nose.X, truck.Origin.Y, nose.Y);
        scenery.Follow(origin, forward * speed, game);
        bool assists = ApplicationState.Current.EnableAssists, laneMode = (int)ApplicationState.Current.DrivingMode >= 1;

        float throttle = Rig.YourThrottle(data);
        // Two ticks of it: what is ours comes back from the game a moment later.
        brakedFor = Rig.YourBrake(data) > 0.3f ? brakedFor + 1 : 0;
        bool yourBrake = brakedFor >= 2;
        if (facts.YouSteer > 0.15f || throttle > 0.15f || yourBrake) quietSince = now;
        // Your brake ends the drive to the mark, your throttle lets it go on.
        if (yourBrake && arrivalDrove && !braked) { braked = true; Rig.Report("Arrival: you braked: over to you. Press the throttle and it goes on"); }
        else if (throttle > 0.5f) braked = false;
        double quiet = now - quietSince;
        float damage = Diary.Damage(data);
        if (lastDamage >= 0 && damage - lastDamage > 0.003f) hitAt = now;
        lastDamage = damage;
        // It steered around something and hit something else: the scan is not to be trusted with the wheel here.
        if (now - hitAt < 0.1 && now - steeredAt < 2 && drive.On)
        {
            benched = now + 600;
            Rig.Report("Autonomy: damage while steering past a tight spot: it keeps its hands off for ten minutes");
        }

        // The menu on the mark pauses the game: the arrival helper has to know, everything else waits.
        bool mayArrive = told && assists && laneMode && Switches.Arrival && facts.YouSteer < 0.5f && !braked && !Wheel.Shared.Above(Hand.Arrival, now);
        var goal = Switches.Arrival ? arrival.Step(now, data, rig, game, facts, mayArrive, quiet) : null;
        arrivalDrove = goal is { Driving: true };
        if (goal == null) braked = false;
        else if (braked) goal = goal with { Status = "You braked: over to you. Press the throttle and I go on." };
        if (data.paused) { LetGo(now); return; }

        Measure(data, rig.Count);
        var halves = new List<float> { 1.275f };
        float top = 4f;
        foreach (var b in boxes.Take(rig.Count - 1)) { halves.Add(b.HalfWidth); top = MathF.Max(top, b.Height); }
        if (halves.Count < rig.Count) halves.Add(1.29f);
        var model = Longer(RigModel.From(rig, halves), rig);
        var poses = RigModel.Poses(rig);

        // ---- the scan ----
        var scene = scenery.Now;
        bool covered = scene != null && scene.Covers(nose, 50f);
        if (scene != null && sceneTrust.Step(scene.Hard, model.BoxOf(0, poses[0]), truck.Origin.Y, speed, now - hitAt < 2) is { } doubt) Rig.Report("Autonomy: " + doubt);
        Walls.Doubted = !sceneTrust.Good;
        bool usable = covered && sceneTrust.Good && told;
        Vector3[] line = facts.Route.Length > 1 ? facts.Route : facts.Lane;
        bool arriving = goal is { Driving: true };
        if (usable && !arriving && line.Length > 1 && MathF.Abs(speed) < 28f)
        {
            // Into the other direction's half only while nobody is coming there, and never far on the open road.
            bool coming = facts.Others.Any(o => o.Speed < -2f && o.Along is > -10f and < 160f);
            float wide = speed > 45f / 3.6f ? 1.2f : FitJudge.Aside;
            var beside = facts.Standing.Where(b => !Own(b, poses, model) && Side(line, b.Centre) > 2.2f).ToArray();
            job = new Job(now, FitDrive.FromHere(line, nose, forward), model, poses, scene!, beside, speed, facts.Curvature, top, coming ? MathF.Min(wide, 0.7f) : wide, wide);
            work.Set();
        }
        else { job = null; made = null; }

        // ---- the wheel ----
        var plan = made;
        float wanted = plan == null ? 0f : plan.Plan.Steer(plan.Rig, poses[0], speed);
        var fit = drive.Step(new FitView(now, sceneTrust.Good && !arriving && !backOut.Busy && assists && laneMode && Switches.TightFit && now > benched && !Wheel.Shared.Above(Hand.TightFit, now)
                                              && !Rig.PassingOpposite && data.truckInt.gear >= 0 && !data.truckBool.parkingBrake,
            facts.YouSteer > 0.5f || throttle > 0.9f, speed, usable ? plan?.Fit : null, plan == null ? 9 : now - plan.Time, wanted, facts.Gain, data.truckFloat.gameSteer, model.Length));
        if (fit.Note != null)
        {
            Rig.Report("Autonomy: " + fit.Note);
            if (fit.Steer != null && now - soundAt > 10) { soundAt = now; Sound(DefaultAudio.SoftWarning); }
        }

        // ---- closed ahead: back up and go round ----
        if (told && facts.Further.Length > 10) lastRoute = (facts.Further, nose, now);
        else if (told && facts.Route.Length > 10 && (now - lastRoute.Time > 10 || Vector2.Distance(lastRoute.At, nose) > 3f)) lastRoute = (facts.Route, nose, now);
        BackJob? Way()
        {
            if (!usable || !scene!.Covers(nose, 40f) || now - lastRoute.Time > 120 || Vector2.Distance(lastRoute.At, nose) > 45f) return null;
            bool coming = facts.Others.Any(o => o.Speed < -2f && o.Along is > -10f and < 160f);
            return new BackJob(model, backOut.Came(poses, truck.Origin.Y), lastRoute.Line, scene.Hard, scene.Rails, scene.Ways,
                facts.Standing.Where(b => !Own(b, poses, model)).ToArray(), Overheads, facts.Behind, coming ? 0.7f : FitJudge.Aside);
        }
        var bumper = new Box(nose + forward * 0.3f, forward, 0.4f, 1.15f);
        var back = backOut.Step(new BackView(now, usable && !arriving && assists && laneMode && Switches.BackOut && now > benched && !Wheel.Shared.Above(Hand.BackOut, now)
                                                  && !Rig.PassingOpposite && !data.truckBool.parkingBrake,
            facts.YouSteer > 0.5f || throttle > 0.5f, facts.Waits, speed, data.truckInt.gear, model, poses, truck.Origin.Y, drive.Stood(now), now - hitAt,
            usable && MathF.Abs(speed) < 0.3f && (scene!.Hard.Hits(bumper, truck.Origin.Y, 0f, Overheads) || scene.Rails.Hits(bumper, truck.Origin.Y, 0f, Overheads)),
            facts.Behind, facts.Approaching, facts.Gain, data.truckFloat.gameSteer, Way));
        BackOrder.Now = back.Order;
        if (back.Note != null)
        {
            Rig.Report("Autonomy: " + back.Note);
            if (back.Alarm) Sound(DefaultAudio.Warning); else if (back.Order != null || back.Steer != null) Sound(DefaultAudio.SoftWarning);
        }
        if (back.Panel != "") fit = fit with { Panel = back.Panel, Cap = back.Hold is 0f ? 0f : null, StopIn = null };

        float? cap = fit.Cap, hold = null;
        string why = fit.Cap != null ? "tight spot" : "";
        if (back.Hold is > 0f) (hold, why) = (back.Hold, "going round what is in the way");
        if (back.Steer is { } bs) Steer(bs, Hand.BackOut, now);
        else if (fit.Steer is { } s) Steer(s, Hand.TightFit, now);
        else if (goal is { Curvature: { } c })
        {
            float limit = LaneKeep.SteerLimit(speed, facts.Gain);
            Steer(Math.Clamp(c / facts.Gain, -limit, limit), Hand.Arrival, now);
        }
        else LetGo(now);
        if (goal is { Speed: { } drivesAt }) (hold, why) = (drivesAt, "delivery mark");
        if (goal is { Press: true } && Switches.PressEnter) Press(enterKey, new ControlVariables { activate = true });
        if (goal != null && goal.Status != arrivalTold && goal.Status.Length > 0 && !goal.Status.Contains(" m.")) { arrivalTold = goal.Status; Rig.Report("Arrival: " + goal.Status); }

        // ---- lights, signals, trust ----
        string waveText = "";
        if (told && Switches.GreenWave && assists && speed is > 4f and < 62f / 3.6f && facts.Route.Length > 1 && Lights(now, front, forward, speed, facts) is { } w)
        {
            waveText = w.Reason;
            if (w.Speed is { } ws && ws < speed) { cap = MathF.Min(cap ?? 99f, ws); if (why == "") why = "catching the green light"; }
        }
        if (told && Switches.Courtesy) Manner(now, data, facts, speed, model.Length, assists);
        TightPlan? shown = plan?.Plan;
        float room = shown?.Pinch is { } tight ? MathF.Min(tight.Left, tight.Right) : 9f;
        var sure = trust.Step(new TrustView(now, speed)
        {
            Line = line.Length > 1, Route = facts.Route.Length > 1, Off = facts.Route.Length > 1 || facts.Off > 50f ? null : facts.Off, Heading = facts.Heading,
            Scanned = usable, Room = shown?.Pinch == null ? null : room, RoomAt = shown?.Pinch?.Ahead ?? 0f,
            Steering = MathF.Abs(data.truckFloat.gameSteer) / LaneKeep.SteerLimit(speed, facts.Gain), Sideways = speed * speed * MathF.Abs(facts.Bend),
        });
        Wish.Now = cap != null || hold != null || fit.StopIn != null ? new Wish(now, cap, hold, fit.StopIn, why, fit.End) : Wish.None;

        // ---- what to show ----
        if (plan?.Bridge is { } low && now - bridgeAt > 20)
        {
            bridgeAt = now;
            Rig.Report($"Autonomy: LOW: {low.Clearance:F1} m of height in {low.Ahead:F0} m, you are {top:F1} m high");
            Sound(DefaultAudio.Warning);
        }
        if (now - lastView < 0.095) return;
        lastView = now;
        string head = fit.Panel != "" ? fit.Panel : plan?.Bridge is { } b2 ? $"LOW: {b2.Clearance:F1} m in {b2.Ahead:F0} m, you are {top:F1} m" : goal is { Status.Length: > 0 } ? goal.Status
                    : now < loadToldUntil ? loadLine : waveText;
        Events.Current.Publish("Autonomy.View", Show(goal, shown, fit, facts, line, scene, truck, nose, forward, speed, sure, room, head));
        panel = Lines(fit, goal, usable, scene, plan, sure, waveText, facts).ToArray();
    }

    // ---- planning, on its own thread ----

    private void PlanLoop()
    {
        var judge = new FitJudge();
        double bridgeAt = -100, slowTold = -100;
        Low? bridge = null;
        while (planning)
        {
            work.WaitOne(500);
            if (!planning) break;
            if (job is not { } j) { judge.Reset(); continue; }
            try
            {
                var clock = Stopwatch.StartNew();
                var fit = judge.Plan(new TightInput
                {
                    Path = j.Path, Rig = j.Rig, Poses = j.Poses, Field = j.Scene.Hard, Extra = j.Standing, Speed = j.Speed, Curvature = j.Curvature,
                    MaxLeft = j.Left, MaxRight = j.Right, LookAhead = Math.Clamp(j.Speed * 8f, 50f, 120f), Top = Overheads,        // beams and roofs are judged apart, below
                }, j.Scene.Rails);
                var plan = fit.Plan;
                if (j.Time - bridgeAt > 1)
                {
                    bridgeAt = j.Time;
                    bridge = Headroom.Ahead(plan.Path.Length > 1 ? plan.Path : j.Path, j.Rig.WidestHalf, j.Top, j.Scene.Field, Overhead.Empty).Hit;
                }
                double took = clock.Elapsed.TotalMilliseconds;
                if (job != null) made = new Made(j.Time, fit, j.Rig, took, bridge);
                if (took > 250 && j.Time - slowTold > 60) { slowTold = j.Time; Logger.Info($"Autonomy: planning took {took:F0} ms"); }
                Thread.Sleep((int)Math.Clamp(120 - took, 5, 120));     // seven a second is plenty
            }
            catch (Exception e)
            {
                made = null;
                judge.Reset();
                Logger.Warn($"Autonomy: planner: {e.Message}");
                Thread.Sleep(1000);
            }
        }
    }

    private const float Overheads = 3.7f;      // some gate beams that trucks do pass hang at 3.8 to 4 m in the map files

    private static bool Own(Box box, RigPose[] poses, RigModel model)
    {
        for (int i = 0; i < model.Count; i++) if (Vector2.Distance(model.BoxOf(i, poses[i]).Centre, box.Centre) < 4f) return true;
        return false;
    }

    // Metres from a line.
    private static float Side(Vector3[] line, Vector2 at)
    {
        float best = float.MaxValue;
        for (int i = 0; i + 1 < line.Length; i++)
        {
            Vector2 a = new(line[i].X, line[i].Z), d = new Vector2(line[i + 1].X, line[i + 1].Z) - a;
            float t = d.LengthSquared() < 1e-4f ? 0f : Math.Clamp(Vector2.Dot(at - a, d) / d.LengthSquared(), 0f, 1f);
            best = MathF.Min(best, Vector2.Distance(a + d * t, at));
        }
        return best;
    }

    // ---- the load ----

    // A load can stick out ahead of the trailer and behind it.
    private RigModel Longer(RigModel model, List<Unit> rig)
    {
        if (boxes.Length == 0 || rig.Count < 2) return model;
        var units = model.Units.ToArray();
        for (int i = 1; i < units.Length && i <= boxes.Length; i++)
        {
            var b = boxes[i - 1];
            if (!b.Sure) continue;
            units[i] = units[i] with { Front = b.Front - rig[i].Axle, Rear = MathF.Min(b.Rear - rig[i].Axle, -0.5f) };
        }
        return new RigModel(units[0], units[1..]);
    }

    private void Measure(GameTelemetryData data, int parts)
    {
        var on = data.trailers.Where(t => t.comBool.attached && t.comUI.wheelCount > 0).Take(parts - 1).ToArray();
        string cargo = data.configString.cargoId ?? "";
        bool loaded = data.configBool.isCargoLoaded;
        string key = on.Length == 0 ? "" : string.Join("|", on.Select(t => $"{t.conString.id}/{t.conString.cargoAccessoryId}/{t.conString.bodyType}/{t.conString.chainType}/{t.comUI.wheelCount}")) + $"|{cargo}|{loaded}";
        if (key == boxesFor) return;
        boxesFor = key;
        boxes = Array.Empty<LoadBox>();
        if (key == "") return;
        var keys = on.Select((t, i) => new TrailerKey(t.conString.id ?? "", t.conString.cargoAccessoryId ?? "", t.conString.bodyType ?? "", t.conString.chainType ?? "", i, on.Length,
            t.comVector.hookPosition, t.comVector.wheelPositions.Take(Math.Clamp(t.comUI.wheelCount, 0, 16)).ToArray())).ToArray();
        Rig.Report($"Autonomy: trailer {key}");
        scenery.Ask((_, files) => new Thread(() =>
        {
            try
            {
                lock (courtesy)     // one lookup at a time
                {
                    sizes ??= new LoadSize(files);
                    var found = keys.Select(k => sizes.Of(k, cargo, loaded)).ToArray();
                    if (boxesFor != key) return;
                    boxes = found;
                    foreach (var b in found)
                        Rig.Report($"Autonomy: {(b.Sure ? "" : "not in the game's files, assuming ")}{b.HalfWidth * 2f:F2} m wide, {b.Height:F2} m high, {b.Length:F1} m long{(b.Wide || b.High || b.Long ? " (OVERSIZED)" : "")}");
                    if (found.FirstOrDefault(b => b.Wide || b.High || b.Long) is { } big)
                    {
                        loadLine = $"OVERSIZED LOAD: {big.HalfWidth * 2f:F1} m wide, {big.Height:F1} m high, {big.Length:F0} m long. Taking the wide way";
                        loadToldUntil = Wheel.Time + 15;
                    }
                }
            }
            catch (Exception e) { sizes = null; Logger.Warn($"Autonomy: load size: {e.Message}"); }
        }) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "FSD Awareness: load size" }.Start());
    }

    // ---- signals ----

    private WaveOut? Lights(double now, Vector3 front, Vector2 forward, float speed, Facts facts)
    {
        var seen = new List<LightSeen>();
        foreach (var l in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? [])
        {
            if (l.type != SemaphoreType.TRAFFICLIGHT || l.position == Vector3.Zero) continue;
            var z = Vector3.Transform(Vector3.UnitZ, l.rotation);
            var axis = new Vector2(z.X, z.Z);
            if (axis.LengthSquared() < 0.1f) continue;
            // The game counts lights anew in every sector: where it stands tells one from another.
            Vector3 at = l.GetWorldCoordinates();
            var light = new LightSeen(HashCode.Combine(l.id, (int)MathF.Round(at.X), (int)MathF.Round(at.Z)), at, Vector2.Normalize(axis), (LightPhase)l.state, l.time_remaining);
            seen.Add(light);
            wave.Watch(now, light.Id, light.Phase, light.Left);
        }
        if (lights.Step(seen, front, forward, speed) is not { } mine) return null;
        int queue = facts.Others.Count(o => MathF.Abs(o.Side) < 1.6f && o.Along > 0f && o.Along < mine.Ahead + 5f && MathF.Abs(o.Speed) < 1f);
        float set = MathF.Min(ApplicationState.Current.DesiredSpeed, 60f / 3.6f);
        if (set < 4f) set = speed;
        var o = wave.Step(now, speed, set, new LightAhead(mine.Light.Id, mine.Light.Phase, mine.Light.Left, mine.Ahead, queue));
        if (o.Speed != null && now - waveToldAt > 30) { waveToldAt = now; Rig.Report($"Autonomy: {o.Reason}"); }
        return o;
    }

    private void Manner(double now, GameTelemetryData data, Facts facts, float speed, float length, bool assists)
    {
        bool hazards = data.truckBool.blinkerLeftActive && data.truckBool.blinkerRightActive;
        var o = courtesy.Step(new CourtesyView(now, speed, MathF.Max(0f, data.truckFloat.speedLimit), length, Rig.Blinker(data), hazards, facts.Changing, facts.Opposite, facts.Bend, facts.Others));
        if (!assists) return;
        if (o.Hazard is { } want && want != hazards && now - hazardAt > 1.2) { hazardAt = now; Press(hazardKey, new ControlVariables { flasher4way = true }); Rig.Report($"Autonomy: hazard lights {(want ? "on" : "off")}: {o.Reason}"); }
        if (o.Flash) { flashUntil = now + 0.45; Rig.Report($"Autonomy: flashed the lights: {o.Reason}"); }
        if (o.Horn) { hornUntil = now + 0.35; Rig.Report($"Autonomy: horn: {o.Reason}"); }
        // Held keys: on while it lasts, and off once.
        bool flash = now < flashUntil, horn = now < hornUntil;
        if (flash || flashing) Hold(flashKey, new ControlVariables { lighthorn = flash });
        if (horn || horning) Hold(hornKey, new ControlVariables { horn = horn });
        (flashing, horning) = (flash, horn);
    }

    // ---- output ----

    // No sound is no reason to stop.
    private static void Sound(DefaultAudio what) { try { AudioHandler.Current.Play(what); } catch { } }

    private void Steer(float steer, Hand hand, double now)
    {
        if (!Wheel.Shared.Take(hand, now, steer)) { steering = false; return; }
        steering = true;
        steeredAt = now;
        Send(steerChannel, new ControlVariables { steering = steer }, new ControlProperties { Weight = 100f });
    }

    private void LetGo(double now)
    {
        if (!steering) return;
        steering = false;
        // The game keeps the last steering it was sent.
        if (Wheel.Shared.Leave(Hand.TightFit, now) | Wheel.Shared.Leave(Hand.Arrival, now) | Wheel.Shared.Leave(Hand.BackOut, now))
            Send(steerChannel, new ControlVariables { steering = 0f }, new ControlProperties { Weight = 100f });
    }

    private static void Press(ControlChannelDefinition key, ControlVariables what) => Send(key, what, new ControlProperties { BooleanType = ControlBooleanType.TrueToToggle });
    private static void Hold(ControlChannelDefinition key, ControlVariables what) => Send(key, what, new ControlProperties { BooleanType = ControlBooleanType.Direct });

    private static void Send(ControlChannelDefinition channel, ControlVariables what, ControlProperties how)
    {
        _ = GameOutput.Current;
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent { ChannelDefinition = channel, Properties = how, Variables = what });
    }

    private View Show(DutyOut? goal, TightPlan? plan, FitOut fit, Facts facts, Vector3[] line, Scenery.Scene? scene, Unit truck, Vector2 nose, Vector2 forward, float speed, TrustOut sure, float room, string head)
    {
        bool toMark = goal is { Line.Length: > 1 };
        bool close = plan is { Verdict: not TightVerdict.Clear } && plan.Path.Length > 1;
        Vector3[] path = toMark ? goal!.Line : close ? plan!.Path : FitDrive.FromHere(line, nose, forward, 0f);
        float set = MathF.Max(speed, 5f);
        float[] speeds = path.Select((_, i) => close && !toMark && i < plan!.Speeds.Length ? MathF.Min(plan.Speeds[i], set) : set).ToArray();
        bool tight = plan?.Pinch != null && room < 1.2f && !toMark;
        return new View
        {
            Hits = scene != null && speed < 26f ? Beams(scene.Field, facts.Standing, truck, nose, forward) : Array.Empty<(Vector3, bool)>(),
            Path = path, Speeds = speeds, Swept = tight ? plan!.Swept : Array.Empty<(Vector3, Vector3)>(),
            Pinch = tight ? plan!.Pinch : null, Ghost = tight ? plan!.Ghost : toMark ? goal!.Ghost : Array.Empty<Box>(), GhostY = tight ? plan!.GhostY : truck.Origin.Y,
            Shifted = fit.Steer != null, Blocked = plan?.Verdict == TightVerdict.Blocked && fit.Panel != "",
            Spot = goal?.Spot, Confidence = sure.Confidence, ConfidenceWhy = sure.Why, Headline = head,
        };
    }

    // A ring of beams from the middle of the cab, denser to the front.
    private static (Vector3, bool)[] Beams(ObstacleField field, Box[] standing, Unit truck, Vector2 nose, Vector2 forward)
    {
        var hits = new List<(Vector3, bool)>(180);
        float y = truck.Origin.Y;
        Vector2 from = nose - forward * 1.5f, right = new(-forward.Y, forward.X);
        for (int i = -90; i <= 90; i++)
        {
            float a = i / 90f, turn = a * MathF.Abs(a) * 2.4f;       // up to 137 degrees to each side
            Vector2 d = forward * MathF.Cos(turn) + right * MathF.Sin(turn);
            if (field.Ray(from, d, y + 0.8f, 65f) is { } far && far > 1.6f) hits.Add((new Vector3(from.X + d.X * far, y + 0.8f, from.Y + d.Y * far), false));
        }
        return hits.ToArray();
    }

    private IEnumerable<Line> Lines(FitOut fit, DutyOut? goal, bool usable, Scenery.Scene? scene, Made? plan, TrustOut sure, string waveText, Facts facts)
    {
        if (fit.Panel != "") yield return new(fit.Panel, fit.Panel.StartsWith("DOES") || fit.Panel.StartsWith("STEER YOURSELF") ? Red : Amber);
        if (goal is { Status.Length: > 0 }) yield return new(goal.Status, goal.Driving ? Green : White);
        if (waveText != "") yield return new(waveText, Green);
        yield return new($"Sure of the way: {sure.Confidence * 100f:F0} %" + (sure.Why != "" ? $" ({sure.Why})" : ""), sure.Confidence > 0.7f ? Green : sure.Confidence > 0.4f ? Amber : Red);
        yield return new("Scan: " + (!sceneTrust.Good ? "wrong here, not used" : scenery.Status), usable ? White : Grey);
        if (fit.Panel == "" && plan?.Plan is { } p)
            yield return new(p.Pinch is { } q ? $"Tightest ahead: {MathF.Min(q.Left, q.Right):F1} m of air in {MathF.Max(q.Ahead, 0f):F0} m" : "Plenty of room ahead", Grey);
        foreach (var b in boxes)
            if (b.Wide || b.High || b.Long) yield return new($"Oversized: {b.HalfWidth * 2f:F1} m wide, {b.Height:F1} m high, {b.Length:F0} m long", Amber);
        if (Switches.TripAdvice && arrival.Trip is { } trip)
        {
            if (trip.Fuel != "") yield return new(trip.Fuel, Amber);
            if (trip.Rest != "") yield return new(trip.Rest, Amber);
        }
        if (arrival.Index == null && arrival.IndexStatus != "") yield return new(arrival.IndexStatus, Grey);
    }

    private void Render()
    {
        var lines = panel;
        if (lines == null) { ImGui.TextColored(Grey, "Waiting for the game."); return; }
        foreach (var l in lines)
        {
            ImGui.PushStyleColor(ImGuiCol.Text, l.Colour);
            ImGui.TextWrapped(l.Text);
            ImGui.PopStyleColor();
        }
    }
}
