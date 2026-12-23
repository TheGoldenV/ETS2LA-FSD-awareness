using System.Collections.Concurrent;
using System.Diagnostics;
using System.Numerics;
using System.Text.Json;
using Autonomy;
using BlindSpotBeeper;
using CrossTraffic;
using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Controls;
using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Shared;
using Hexa.NET.ImGui;
using PathLib;

namespace FsdAwareness;

/// <summary>
///  The one plugin ETS2LA sees. Starts each feature you switched on in its window and explains
///  every action in one line ("why").
/// </summary>
public partial class FsdAwarenessPlugin : Plugin
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.fsdawareness",
        Name = "FSD Awareness",
        Description = "Blind spot, lane change guard, overtaking, signals, cross traffic, emergency braking and more, " +
                      "each switched on or off in the FSD Awareness window (hold the overlay key to click).",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private sealed record Part(string Id, string Name, string Description, Feature Feature);

    private static readonly ArScene scene = new(ArDensity.Full);

    private readonly List<Part> parts = Features().Select(f => new Part(f.Info.Id, f.Info.Name, f.Info.Description, f)).ToList();

    // Your own features and keys, in a file of their own (see "personal" in the project file). Not there: nothing is called.
    static partial void More(List<Feature> features);
    partial void MoreStart();
    partial void MoreStop();
    partial void MoreWindow();

    private static List<Feature> Features()
    {
        var all = new List<Feature>
        {
            new CrossTrafficPlugin(), new PilotPlugin(), new ExitCoachPlugin(), new BlindSpotBeeperPlugin(), new BlindSpotWindowPlugin(), new LaneGuardPlugin(),
            new BlindSpotHoldPlugin(), new BlindSpotMergePlugin(), new EarlySignalPlugin(), new AutoOvertakePlugin(),
            new TwoWayPassPlugin(), new VizPlugin(), scene, new ArLinesPlugin(),
        };
        More(all);
        return all;
    }

    // Switches inside a feature: (key, name, what it does, where it lives, write it).
    private sealed record Option(string Id, string Name, string Description, string Inside, Action<bool> Set, bool Default = true);
    private readonly Option[] options =
    {
        new("thegoldenv.tollguide", "Toll guide",
            "Steers through the middle of toll and border booths, by the barrier posts the game reports, where the route " +
            "is off. Lets go as soon as you steer.", "thegoldenv.crosstraffic", on => Switches.TollGuide = on),
        new("thegoldenv.queuepush", "Queue push",
            "In a dead queue with the left lane still moving: stops about 9 m short of the stopped vehicle, then noses the cab " +
            "across into the left lane at a crawl and pulls the trailer over. Lets go as soon as you steer or press the throttle.",
            "thegoldenv.crosstraffic", on => Switches.QueuePush = on),
        new("thegoldenv.wrongside", "Wrong-side recovery",
            "Driving in the oncoming lane: goes back to your side as soon as it is free (not while you overtake with nobody coming). " +
            "Stopped there for 6 s facing a stopped car: backs off if it has to, then creeps back into your lane. Lets go as soon as you steer or press a pedal.",
            "thegoldenv.crosstraffic", on => Switches.WrongSide = on),
        new("thegoldenv.steerguard", "Steering limiter",
            "Above 50 km/h, if ETS2LA's steering suddenly asks for far more than a road needs (full lock at 100 km/h after a " +
            "route change spun a truck on 13 Dec), holds the wheel on the map lane, limited to what the truck can take, and brakes " +
            "down to 30 km/h. Lets go as soon as you steer.",
            "thegoldenv.crosstraffic", on => Switches.SteerGuard = on),
        new("thegoldenv.turndesire", "Turn desire",
            "Your own indicator means \"take that road\": the next off-ramp, filling station or side street on that side, sharp turns " +
            "included. Slows down and steers there over the blue route and the GPS. Ends when you switch the indicator off or steer.",
            "thegoldenv.crosstraffic", on => Switches.TurnDesire = on),
        new("thegoldenv.bendspeed", "Bend speed",
            "Above 50 km/h, slows down in time for a bend or an exit on the route that is too tight for your speed (an exit taken at " +
            "170 km/h on 20 Dec). Full throttle overrides it.",
            "thegoldenv.crosstraffic", on => Switches.BendSpeed = on),
        new("thegoldenv.rollback", "Rollback guard",
            "If the truck goes backwards with the assists on and nobody at the pedals: stops it and selects drive.",
            "thegoldenv.crosstraffic", on => Switches.RollBack = on),
        new("thegoldenv.greenfirst", "Green line first",
            "Follows the green map lane instead of the blue route for a moment when the blue one jumps a lane sideways just ahead at " +
            "over 60 km/h, still runs beside you after a turn or a queue push, or goes into a road the game has closed.",
            "thegoldenv.crosstraffic", on => Switches.GreenFirst = on),
        new("thegoldenv.pullover", "Pull over when lost",
            "On a motorway with the route lost and nothing steering: signals, moves onto the emergency lane if it is free and stops there. " +
            "Goes back by itself when the route is back and there is a gap.",
            "thegoldenv.crosstraffic", on => Switches.PullOver = on),
        new("thegoldenv.jamlane", "Emergency lane in jams",
            "In a standing queue on a motorway, with the lane to the left not moving either: passes it on the emergency lane at up to 30 km/h " +
            "and goes back in when the queue is passed or the emergency lane ends.",
            "thegoldenv.crosstraffic", on => Switches.JamLane = on),
        new("thegoldenv.swerve", "Swerve onto the emergency lane",
            "When braking alone would hit the vehicle ahead and there is time to get clear of it: steers onto the free emergency lane while " +
            "braking. Also with the assists off. Lets go when you steer.",
            "thegoldenv.crosstraffic", on => Switches.Evade = on),
        new("thegoldenv.tightfit", "Steer past tight spots",
            "Where the route would take the truck, the trailer or an oversized load into a booth, pole or wall, or closer than about 35 cm: bends the way around " +
            "it, below 50 km/h, and stops when there is no way through. Lets go as soon as you steer. Off: only shows the tight spot.",
            "thegoldenv.autonomy", on => Switches.TightFit = on),
        new("thegoldenv.backout", "Back up and go round",
            "New, untried in the game. Standing with a wall, booth or island in the way and nothing else to wait for: looks for a way round it, drives it in thought " +
            "with the whole rig, then backs up the way it came, as short as possible, and takes that way. At most three times in one place. One trailer. Lets go as soon as you steer or press a pedal.",
            "thegoldenv.autonomy", on => Switches.BackOut = on),
        new("thegoldenv.arrival", "Drive to the delivery mark",
            "At the end of the job: finds the mark in the yard, drives onto it at walking pace, forwards only, and stops there. Lets go as soon as you steer or press a pedal.",
            "thegoldenv.autonomy", on => Switches.Arrival = on),
        new("thegoldenv.pressenter", "Press Enter on the mark",
            "Standing on the delivery mark: presses the game's activate key once, to open the delivery screen. You choose there. Never at anything that costs money.",
            "thegoldenv.autonomy", on => Switches.PressEnter = on),
        new("thegoldenv.greenwave", "Catch the green light",
            "Up to 60 km/h: eases off early for a red light, so that you roll through as it turns green. Only at lights whose timing it has seen, never faster than your set speed.",
            "thegoldenv.autonomy", on => Switches.GreenWave = on),
        new("thegoldenv.courtesy", "Trucker manners",
            "Thanks whoever let you in with the hazard lights, warns those behind of the end of a queue, flashes a truck back in after it has passed you.",
            "thegoldenv.autonomy", on => Switches.Courtesy = on),
        new("thegoldenv.tripadvice", "Fuel and rest advice", "Says in time when the fuel or your driving hours will not last to the destination.",
            "thegoldenv.autonomy", on => Switches.TripAdvice = on),
        new("thegoldenv.planrepair", "Repair the blue route",
            "Mends Pathfinding's plan while you drive: a lane change that comes too late goes on from the lane you are in, a jump sideways between two junctions " +
            "takes the way that joins up, and lanes for cars only at toll gates are left to the cars. Where the route runs through a booth or an island, it takes the lane the game's trucks use. Nothing on disk is changed. The lane guard uses it too, and the exit coach does nothing without it.",
            "thegoldenv.exitcoach", on => PlanRepair.On = on),
        new("thegoldenv.planrestart", "Find the route again inside junctions",
            "Untried in the game. Pathfinding cannot start a route while you are in a junction; this starts it there.",
            "thegoldenv.exitcoach", on => PlanRepair.Restart = on, false),
        new("thegoldenv.arfull", "Full detail",
            "Also draws the laser hits on booths, poles and walls, the vehicles that matter and how far it can see at a crossing. " +
            "Off: only the way ahead, the tightest spot and where it stops.",
            "thegoldenv.arscene", on => scene.Density = on ? ArDensity.Full : ArDensity.Calm),
        new("thegoldenv.armotion", "Moving lights and arrows",
            "Lets the arrows and the light run along the way ahead, the laser beam turn and the marks pulse. Off: the picture lies still on the road.",
            "thegoldenv.arscene", on => scene.Moving = on, false),
        new("thegoldenv.arcolours", "Colours for red-green colour blindness", "Blue and orange in place of green and red.",
            "thegoldenv.arscene", on => scene.ColourBlind = on, false),
    };

    private static readonly string SettingsFile = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "ETS2LA", "thegoldenv.fsdawareness.json");

    private readonly object gate = new();
    private Dictionary<string, bool> wanted = new();
    private volatile bool dirty, stopping;

    private readonly WhyLog why = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly ConcurrentQueue<(double T, string Kind, string Who, string? Reason)> acts = new();
    private readonly Dictionary<string, double> lastAct = new();
    private volatile PlannedPathData? path;
    private (int Lane, int Target) planned;
    private int blinker;

    private readonly object switching = new(); // starting and stopping features, one at a time

    private readonly WindowDefinition window = new()
    {
        Title = "FSD Awareness",
        Width = 380,
        Height = 430,
        X = 40,
        Y = 700,
        Alpha = 0.85f,
    };

    public override void OnEnable()
    {
        stopping = false;
        wanted = Load();
        GameTelemetry.Current.ReadTrailerData = true;
        Events.Current.Subscribe<string>("Tgv.Note", OnNote);
        Events.Current.Subscribe<ControlEvent>(GameOutput.Current.EventString, OnControl);
        Events.Current.Subscribe<PlannedPathData>("Pathfinding.PlannedPathData", OnPath);
        OverlayHandler.Current.RegisterWindow(window, Render);
        still.Start();
        MoreStart();
        Apply();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        stopping = true;
        still.Stop();
        base.OnDisable();
        MoreStop();
        lock (switching) foreach (var p in parts) Stop(p);
        Events.Current.Unsubscribe<string>("Tgv.Note", OnNote);
        Events.Current.Unsubscribe<ControlEvent>(GameOutput.Current.EventString, OnControl);
        Events.Current.Unsubscribe<PlannedPathData>("Pathfinding.PlannedPathData", OnPath);
        OverlayHandler.Current.UnregisterWindow(window);
    }

    public override void Tick()
    {
        if (stopping) return;
        if (dirty) { dirty = false; Save(); Apply(); }
        if (FileCaches.Step() is { } mended) Logger.Info(mended);
        Watch();
        if (load.Step(clock.Elapsed.TotalSeconds, parts.Where(p => p.Feature.Running).Select(p => (p.Name, p.Feature.Used)), scene.DrawCost) is { } busy) Rig.Report(busy);
    }
    private readonly PcLoad load = new();
    private readonly StoodStill still = new(line => Rig.Report(line));

    // ---- switching features on and off ----

    private Dictionary<string, bool> Load()
    {
        var on = parts.ToDictionary(p => p.Id, _ => true); // as they all ran before the merge
        foreach (var o in options) on[o.Id] = o.Default;
        try
        {
            if (File.Exists(SettingsFile) &&
                JsonSerializer.Deserialize<Dictionary<string, bool>>(File.ReadAllText(SettingsFile)) is { } saved)
                foreach (var (id, value) in saved) if (on.ContainsKey(id)) on[id] = value;
        }
        catch (Exception e) { Logger.Warn($"FSD Awareness: settings unreadable, all on: {e.Message}"); }
        return on;
    }

    private void Save()
    {
        try
        {
            Dictionary<string, bool> copy;
            lock (gate) copy = new(wanted);
            File.WriteAllText(SettingsFile, JsonSerializer.Serialize(copy, new JsonSerializerOptions { WriteIndented = true }));
        }
        catch (Exception e) { Logger.Warn($"FSD Awareness: settings not saved: {e.Message}"); }
    }

    private void Apply()
    {
        foreach (var o in options)
        {
            bool want;
            lock (gate) want = wanted.GetValueOrDefault(o.Id, o.Default);
            o.Set(want);
        }
        lock (switching)
        foreach (var p in parts)
        {
            bool on;
            lock (gate) on = wanted.GetValueOrDefault(p.Id, true)
                             && !(p.Feature is ArLinesPlugin && wanted.GetValueOrDefault(scene.Info.Id, true));   // not two drawings on one road
            if (on && !p.Feature.Running && !stopping) Start(p);
            else if (!on && p.Feature.Running) Stop(p);
        }
    }

    private static void Start(Part p)
    {
        try
        {
            p.Feature.OnEnable();
            Logger.Info($"FSD Awareness: {p.Name} on");
        }
        catch (Exception e) { Logger.Error($"FSD Awareness: {p.Name} did not start: {e.Message}"); }
    }

    private static void Stop(Part p)
    {
        if (!p.Feature.Running) return;
        try
        {
            p.Feature.Halt();      // let a tick under way finish first
            p.Feature.OnDisable(); // then it lets go of the pedals, wheel and indicators
            Logger.Info($"FSD Awareness: {p.Name} off");
        }
        catch (Exception e) { Logger.Error($"FSD Awareness: {p.Name} did not stop cleanly: {e.Message}"); }
    }

    // ---- why ----

    private void OnNote(string line) => why.Claim(clock.Elapsed.TotalSeconds, line);

    // First in line for it: what this mends, everybody after us gets mended.
    private void OnPath(PlannedPathData data)
    {
        PlanRepair.Step(data);
        path = data;
    }

    // Which feature a control channel belongs to.
    private static string? Owner(string id) => id switch
    {
        "BlindSpotHold.Brake" => "Blind spot hold",
        "CrossTraffic.TollGuide" => "Toll guide",
        "BlindSpotBeeper.AutoOvertake" => "Auto overtake",
        "BlindSpotBeeper.EarlySignal" => "Early signal",
        "BlindSpotBeeper.ExitCoach" => "Exit coach",
        "BlindSpotBeeper.JunctionChange" => "Junction change",
        "BlindSpotBeeper.TurnSignal" => "Turn signal",
        "BlindSpotBeeper.TwoWayPass" => "Two-way overtake",
        _ when id.StartsWith("CrossTraffic.") => "Cross traffic",
        _ when id.StartsWith("BlindSpotBeeper.") => "Blind spot",
        _ => null,
    };

    // On whichever thread publishes: only queue.
    private void OnControl(ControlEvent e)
    {
        OutputWatch.Seen(e);
        try
        {
            if (e.ChannelDefinition?.Id is not { } id || Owner(id) is not { } who || e.Variables is not { } v) return;
            double now = clock.Elapsed.TotalSeconds;
            if (v.aforward is float a && a < -0.05f) acts.Enqueue((now, "braking", who, id.StartsWith("CrossTraffic.") ? Rig.PedalWhy : null));
            else if (v.aforward is float b && b > 0.05f && id.StartsWith("CrossTraffic.")) acts.Enqueue((now, "pulling away", who, Rig.PedalWhy));
            if (id == "CrossTraffic.LaneKeep" && v.steering is float s && MathF.Abs(s) > 0.001f) acts.Enqueue((now, "steering on the map lane", who, null));
            if (id == "CrossTraffic.TollGuide" && v.steering is float g && MathF.Abs(g) > 0.001f) acts.Enqueue((now, "steering through the booth", who, null));
            if (id is "CrossTraffic.Reverse" && v.gearreverse == true) acts.Enqueue((now, "reversing", who, null));
        }
        catch { } // never break the bus
    }

    private void Watch()
    {
        double now = clock.Elapsed.TotalSeconds;
        string time = DateTime.Now.ToString("HH:mm:ss");

        // Our own features acting: a new line when one starts, not 10 a second while it lasts.
        while (acts.TryDequeue(out var act))
        {
            string key = act.Kind + act.Who;
            bool fresh = !lastAct.TryGetValue(key, out double last) || act.T - last > 2;
            lastAct[key] = act.T;
            if (fresh) Tell(why.Action(act.T, time, act.Kind, 0, act.Who, act.Reason));
        }

        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) return;

        int now_blinker = Rig.Blinker(data);
        if (now_blinker != 0 && now_blinker != blinker) Tell(why.Action(now, time, "indicator", now_blinker));
        blinker = now_blinker;

        try
        {
            var first = path?.PlannedPath.FirstOrDefault();
            var next = first != null ? (first.laneIndex, first.targetLaneIndex) : default;
            if (next != planned && next.Item2 != 0 && first != null)
            {
                var change = Geometry.Change(first.laneIndex, first.targetLaneIndex, (int)first.direction);
                if (change.Side != 0) Tell(why.Action(now, time, "lane change", change.Side));
            }
            planned = next;
        }
        catch { } // the route changes under us
    }

    private static void Tell(string line) => Rig.Report($"Why: {line}");

    // ---- window ----

    private static readonly Vector4 Grey = new(0.65f, 0.65f, 0.65f, 1f), Green = new(0.4f, 0.85f, 0.4f, 1f);

    private void Render()
    {
        ImGui.TextColored(Grey, "Hold the overlay key to click.");
        foreach (var p in parts)
        {
            bool on;
            lock (gate) on = wanted.GetValueOrDefault(p.Id, true);
            if (ImGui.Checkbox(p.Name, ref on))
            {
                lock (gate) wanted[p.Id] = on;
                dirty = true;
            }
            if (ImGui.IsItemHovered()) ImGui.SetTooltip(p.Description);
            if (on != p.Feature.Running)
            {
                ImGui.SameLine();
                ImGui.TextColored(Grey, p.Feature is ArLinesPlugin && scene.Running ? "while AR drive view is off" : on ? "starting" : "stopping");
            }
            foreach (var o in options.Where(o => o.Inside == p.Id))
            {
                bool sub;
                lock (gate) sub = wanted.GetValueOrDefault(o.Id, o.Default);
                ImGui.Indent();
                if (ImGui.Checkbox(o.Name, ref sub))
                {
                    lock (gate) wanted[o.Id] = sub;
                    dirty = true;
                }
                if (ImGui.IsItemHovered()) ImGui.SetTooltip(o.Description);
                ImGui.Unindent();
            }
        }
        MoreWindow();
        ImGui.Separator();
        ImGui.Text("Why");
        var lines = why.Lines;
        if (lines.Count == 0) ImGui.TextColored(Grey, "Nothing yet.");
        for (int i = lines.Count - 1; i >= 0; i--)
        {
            if (i == lines.Count - 1) ImGui.PushStyleColor(ImGuiCol.Text, Green);
            ImGui.TextWrapped(lines[i]);
            if (i == lines.Count - 1) ImGui.PopStyleColor();
        }
    }
}
