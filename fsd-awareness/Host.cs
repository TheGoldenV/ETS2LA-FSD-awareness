using System.Collections.Concurrent;
using System.Diagnostics;
using System.Numerics;
using System.Text.Json;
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
///  The one plugin ETS2LA sees. Starts each feature you switched on in its window, explains
///  every action in one line ("why"), and saves the last moments on numpad +.
/// </summary>
public class FsdAwarenessPlugin : Plugin
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.fsdawareness",
        Name = "FSD Awareness",
        Description = "Blind spot, lane change guard, overtaking, signals, cross traffic, emergency braking and more, " +
                      "each switched on or off in the FSD Awareness window (hold the overlay key to click). " +
                      "Numpad + saves the last moments for review.",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private sealed record Part(string Id, string Name, string Description, Feature Feature);

    private readonly List<Part> parts = new Feature[]
    {
        new CrossTrafficPlugin(), new BlindSpotBeeperPlugin(), new BlindSpotWindowPlugin(), new LaneGuardPlugin(),
        new BlindSpotHoldPlugin(), new BlindSpotMergePlugin(), new EarlySignalPlugin(), new AutoOvertakePlugin(),
        new TwoWayPassPlugin(), new VizPlugin(), new ArLinesPlugin(), new BarrierPhotosPlugin(),
    }.Select(f => new Part(f.Info.Id, f.Info.Name, f.Info.Description, f)).ToList();

    // Switches inside a feature: (key, name, what it does, where it lives, write it).
    private sealed record Option(string Id, string Name, string Description, string Inside, Action<bool> Set);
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
            "Stopped for 10 s on the wrong side of the road, facing a stopped car: backs off if it has to, then indicates right " +
            "and creeps back into your lane. Lets go as soon as you steer or press a pedal.",
            "thegoldenv.crosstraffic", on => Switches.WrongSide = on),
        new("thegoldenv.steerguard", "Steering limiter",
            "Above 50 km/h, if ETS2LA's steering suddenly asks for far more than a road needs (full lock at 100 km/h after a " +
            "route change spun a truck on 13 Dec), holds the wheel on the map lane, limited to what the truck can take, and brakes " +
            "down to 30 km/h. Lets go as soon as you steer.",
            "thegoldenv.crosstraffic", on => Switches.SteerGuard = on),
    };

    private static readonly string SettingsFile = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "ETS2LA", "thegoldenv.fsdawareness.json");

    private readonly object gate = new();
    private Dictionary<string, bool> wanted = new();
    private volatile bool dirty, stopping;

    private readonly WhyLog why = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly ConcurrentQueue<(double T, string Kind, string Who)> acts = new();
    private readonly Dictionary<string, double> lastAct = new();
    private volatile PlannedPathData? path;
    private (int Lane, int Target) planned;
    private int blinker;

    // Three keys, one per kind of problem, so each recording says what to look at.
    private sealed record SaveKey(ControlDefinition Control, string Kind, string Key, string What)
    {
        public bool Down;
        public EventHandler<ControlChangeEventArgs>? Handler;
    }
    private readonly SaveKey[] saveKeys =
    {
        Key("Save", "Add", "speed", "numpad +", "speed and braking (braked for nothing, did not brake, did not speed up)"),
        Key("SaveSteering", "Subtract", "steering", "numpad -", "steering (a lane change into something, a zero-distance change, gave up steering)"),
        Key("SaveRoute", "NumberPadEnter", "route", "numpad Enter", "the route (wrong lane, wrong barrier, missed exit, route lost)"),
    };
    private static SaveKey Key(string id, string bind, string kind, string key, string what) => new(new ControlDefinition
    {
        Id = $"TheGoldenV.FsdAwareness.{id}",
        Name = $"FSD Awareness: save a problem with {kind}",
        Description = $"Saves the last few seconds to a recording marked as a problem with {what}.",
        DefaultKeybind = bind,
        Type = ControlType.Boolean,
    }, kind, key, what);
    private double lastSave = -10;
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
        foreach (var k in saveKeys)
        {
            k.Handler = (_, e) => OnSaveKey(k, e);
            try { ControlsBackend.Current.RegisterControl(k.Control); } catch (Exception e) { Logger.Warn($"FSD Awareness: {k.Key}: {e.Message}"); }
            try { ControlsBackend.Current.On(k.Control.Id, k.Handler); } catch (Exception e) { Logger.Warn($"FSD Awareness: {k.Key}: {e.Message}"); }
        }
        OverlayHandler.Current.RegisterWindow(window, Render);
        Apply();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        stopping = true;
        base.OnDisable();
        lock (switching) foreach (var p in parts) Stop(p);
        foreach (var k in saveKeys)
            try { if (k.Handler != null) ControlsBackend.Current.UnregisterListener(k.Control.Id, k.Handler); } catch { }
        Events.Current.Unsubscribe<string>("Tgv.Note", OnNote);
        Events.Current.Unsubscribe<ControlEvent>(GameOutput.Current.EventString, OnControl);
        Events.Current.Unsubscribe<PlannedPathData>("Pathfinding.PlannedPathData", OnPath);
        OverlayHandler.Current.UnregisterWindow(window);
    }

    public override void Tick()
    {
        if (stopping) return;
        if (dirty) { dirty = false; Save(); Apply(); }
        Watch();
    }

    // ---- switching features on and off ----

    private Dictionary<string, bool> Load()
    {
        var on = parts.ToDictionary(p => p.Id, _ => true); // as they all ran before the merge
        foreach (var o in options) on[o.Id] = true;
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
            lock (gate) want = wanted.GetValueOrDefault(o.Id, true);
            o.Set(want);
        }
        lock (switching)
        foreach (var p in parts)
        {
            bool on;
            lock (gate) on = wanted.GetValueOrDefault(p.Id, true);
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

    private void OnPath(PlannedPathData data) => path = data;

    // Which feature a control channel belongs to.
    private static string? Owner(string id) => id switch
    {
        "BlindSpotHold.Brake" => "Blind spot hold",
        "CrossTraffic.TollGuide" => "Toll guide",
        "BlindSpotBeeper.AutoOvertake" => "Auto overtake",
        "BlindSpotBeeper.EarlySignal" => "Early signal",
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
            if (v.aforward is float a && a < -0.05f) acts.Enqueue((now, "braking", who));
            else if (v.aforward is float b && b > 0.05f && id.StartsWith("CrossTraffic.")) acts.Enqueue((now, "pulling away", who));
            if (id == "CrossTraffic.LaneKeep" && v.steering is float s && MathF.Abs(s) > 0.001f) acts.Enqueue((now, "steering on the map lane", who));
            if (id == "CrossTraffic.TollGuide" && v.steering is float g && MathF.Abs(g) > 0.001f) acts.Enqueue((now, "steering through the booth", who));
            if (id is "CrossTraffic.Reverse" && v.gearreverse == true) acts.Enqueue((now, "reversing", who));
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
            if (fresh) Tell(why.Action(act.T, time, act.Kind, 0, act.Who));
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

    // ---- numpad + ----

    private void OnSaveKey(SaveKey k, ControlChangeEventArgs e)
    {
        // The backend may send the key as a bool or a number: act on the press only.
        bool down = e.NewValue switch { bool b => b, float f => f > 0.5f, double d => d > 0.5, int i => i != 0, _ => false };
        bool pressed = down && !k.Down;
        k.Down = down;
        if (pressed) SaveMoments(k.Kind, k.Key);
    }

    private void SaveMoments(string kind, string how)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (now - lastSave < 1) return;
        lastSave = now;
        bool recording = parts.First(p => p.Feature is CrossTrafficPlugin).Feature.Running;
        if (!recording)
        {
            AudioHandler.Current.Play(DefaultAudio.Refuse);
            Notify("Not saved: switch Cross traffic on, it does the recording");
            return;
        }
        Events.Current.Publish<string>("Tgv.Save", $"{kind}|you flagged a {kind} problem ({how})");
        AudioHandler.Current.Play(DefaultAudio.Engage);
        Notify($"Saved: {kind} problem");
    }

    private static void Notify(string text) =>
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "FsdAwareness.Save",
            Title = "FSD Awareness",
            Content = text,
            CloseAfter = 3,
        });

    // ---- window ----

    private static readonly Vector4 Grey = new(0.65f, 0.65f, 0.65f, 1f), Green = new(0.4f, 0.85f, 0.4f, 1f);

    private void Render()
    {
        ImGui.TextColored(Grey, "Hold the overlay key to click. Numpad - steering, + speed, Enter route: saves.");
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
                ImGui.TextColored(Grey, on ? "starting" : "stopping");
            }
            foreach (var o in options.Where(o => o.Inside == p.Id))
            {
                bool sub;
                lock (gate) sub = wanted.GetValueOrDefault(o.Id, true);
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
        foreach (var k in saveKeys)
        {
            if (ImGui.Button($"Save: {k.Kind} ({k.Key})")) SaveMoments(k.Kind, "button");
            if (ImGui.IsItemHovered()) ImGui.SetTooltip(k.What);
            if (k != saveKeys[^1]) ImGui.SameLine();
        }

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
