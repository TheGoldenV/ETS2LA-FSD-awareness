using System.Numerics;

using ETS2LA.Backend.Events;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;

namespace BlindSpotBeeper;

/// <summary>
///  Shows what the other plugins see inside ETS2LA's own Visualization page: it adds a small
///  overlay script to that page and feeds it over a websocket on this computer.
/// </summary>
public class VizPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.fsdvisualization",
        Name = "FSD Visualization",
        Description = "Draws the solid things around the truck as soft grey shapes that glow when they are close, blind spots, the merge gap, overtaking room, warned vehicles, barriers and assistant status on ETS2LA's Visualization page. Edits that page while enabled and puts it back when disabled.",
        Version = "0.1.0",
        AuthorName = "TheGoldenV"
    };

    public override float TickRate => 15f;

    private const int Port = 37527; // next to the visualization's own 37525 and 37526

    private VizServer? server;
    private readonly Autonomy.Shapes solids = new();
    private readonly List<Vector3> trail = new();       // where the truck was: the height of the road there
    private volatile Autonomy.View? view;
    private long viewAt;
    private static string PageFile => Path.Combine(AppContext.BaseDirectory, "wwwroot", "Visualization", "index.html");

    // From Cross Traffic Assist, which lives in its own file. Each with when it arrived.
    private volatile int[] threats = Array.Empty<int>();
    private long threatsAt, overtakeAt, hudAt;
    private readonly object guard = new();
    private (Vector3[] Slot, string Text, int Level) overtake = (Array.Empty<Vector3>(), "", 0);
    private (int[] Braking, Vector3[] Gate, bool GateOpen, string[] Lines, int[] Levels) hud =
        (Array.Empty<int>(), Array.Empty<Vector3>(), false, Array.Empty<string>(), Array.Empty<int>());

    private const string White = "#e8e8e8", Green = "#55f07a", Amber = "#ffc23a", Red = "#ff5a48";

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        Events.Current.Subscribe<int[]>("CrossTraffic.Threats", OnThreats);
        Events.Current.Subscribe<(Vector3[], string, int)>("CrossTraffic.Overtake", OnOvertake);
        Events.Current.Subscribe<(int[], Vector3[], bool, string[], int[])>("CrossTraffic.Hud", OnHud);
        Events.Current.Subscribe<Autonomy.View>("Autonomy.View", OnView);
        try { server = new VizServer(Port); }
        catch (Exception ex) { Report($"Could not open port {Port}: {ex.Message}"); }
        AddToPage();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Events.Current.Unsubscribe<int[]>("CrossTraffic.Threats", OnThreats);
        Events.Current.Unsubscribe<(Vector3[], string, int)>("CrossTraffic.Overtake", OnOvertake);
        Events.Current.Unsubscribe<(int[], Vector3[], bool, string[], int[])>("CrossTraffic.Hud", OnHud);
        Events.Current.Unsubscribe<Autonomy.View>("Autonomy.View", OnView);
        server?.Dispose();
        server = null;
        solids.Clear();
        trail.Clear();
        try
        {
            if (File.Exists(PageFile))
            {
                string page = File.ReadAllText(PageFile), clean = VizPage.Remove(page);
                if (clean != page) File.WriteAllText(PageFile, clean);
            }
        }
        catch (Exception ex) { Logger.Warn($"FSD visualization: could not restore the page: {ex.Message}"); }
    }

    // Every time, so an ETS2LA update that replaces the page gets the overlay again.
    private void AddToPage()
    {
        try
        {
            using var stream = typeof(VizPlugin).Assembly.GetManifestResourceStream("BlindSpotBeeper.overlay.js")!;
            string script = new StreamReader(stream).ReadToEnd();
            string page = File.ReadAllText(PageFile);
            string? with = VizPage.Add(page, script);
            if (with == null)
            {
                Report("ETS2LA's visualization page has changed, the overlay could not be added.");
                return;
            }
            if (with == page) return;

            string backup = PageFile + ".tgv-backup";
            File.WriteAllText(backup, VizPage.Remove(page));
            File.WriteAllText(PageFile, with);
            Logger.Info("FSD visualization: overlay added to the visualization page");
        }
        catch (Exception ex) { Report($"Could not edit the visualization page: {ex.Message}"); }
    }

    private static void Report(string problem)
    {
        Logger.Warn($"FSD visualization: {problem}");
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Viz",
            Title = "FSD Visualization",
            Content = problem,
            CloseAfter = 6,
        });
    }

    private void OnThreats(int[] ids)
    {
        threats = ids;
        Interlocked.Exchange(ref threatsAt, Environment.TickCount64);
    }

    private void OnOvertake((Vector3[], string, int) value)
    {
        lock (guard) overtake = value;
        Interlocked.Exchange(ref overtakeAt, Environment.TickCount64);
    }

    private void OnHud((int[], Vector3[], bool, string[], int[]) value)
    {
        lock (guard) hud = value;
        Interlocked.Exchange(ref hudAt, Environment.TickCount64);
    }

    private void OnView(Autonomy.View value) { view = value; Interlocked.Exchange(ref viewAt, Environment.TickCount64); }

    private static bool Fresh(ref long at) => Environment.TickCount64 - Interlocked.Read(ref at) < 1000;

    public override void Tick()
    {
        if (server == null || server.Clients == 0) return;
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) return;
        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) return;

        var scene = new VizScene();
        Vector3 truck = data.truckPlacement.coordinate.ToVector3();
        float speed = Rig.Speed(data);

        // The solid things around it. Only what is new is worked out.
        var model = Autonomy.RigModel.From(rig, new[] { 1.275f, 1.28f });
        var poses = Autonomy.RigModel.Poses(rig);
        scene.Stand(Enumerable.Range(0, Math.Min(model.Count, 4)).Select(k => model.BoxOf(k, poses[k])), truck);
        if (trail.Count == 0 || Vector3.Distance(trail[^1], truck) > 5f)
        {
            if (trail.Count > 0 && Vector3.Distance(trail[^1], truck) > 100f) { trail.Clear(); solids.Clear(); }
            trail.Add(truck);
            if (trail.Count > 24) trail.RemoveAt(0);
        }
        if (Autonomy.Scenery.Latest is { } around)
        {
            float turn = rig[0].Heading * MathF.Tau;
            var facts = Autonomy.Facts.Now;
            solids.Step(around, new Vector2(truck.X - 25f * MathF.Sin(turn), truck.Z - 25f * MathF.Cos(turn)), facts == null ? trail : trail.Concat(facts.Route).Concat(facts.Lane).ToList());
        }

        // Blind spots, riding along with the truck.
        int blinker = Rig.Blinker(data);
        if (blinker == 0) blinker = Rig.HeldSide;
        var blocked = new bool[2];
        foreach (int side in new[] { -1, 1 })
        {
            bool taken = blocked[side < 0 ? 0 : 1] = Rig.Occupied(rig, speed, side);
            string fill = taken ? "rgba(255,60,50,0.36)" : blinker == side ? "rgba(60,230,110,0.28)" : "rgba(200,200,200,0.07)";
            foreach (var quad in Geometry.Zones(rig, side))
                scene.Polygon(true, quad.Select(p => p - truck + new Vector3(0, 0.1f, 0)).ToArray(), fill);
        }

        // The gap to merge into, or where Auto Overtake expects to come back.
        if ((Rig.Gap ?? Rig.PassGap) is { } gap)
        {
            float angle = rig[0].Heading * MathF.Tau;
            var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
            var right = new Vector3(MathF.Cos(angle), 0, -MathF.Sin(angle));
            Vector3 middle = rig[0].Origin - truck + forward * gap.Middle + right * (gap.Side * 4.2f) + new Vector3(0, 0.15f, 0);
            Vector3 half = forward * (gap.Length / 2), wide = right * 1.6f;
            scene.Polygon(true, new[] { middle + half - wide, middle + half + wide, middle - half + wide, middle - half - wide },
                          gap.Open ? "rgba(60,230,110,0.45)" : "rgba(255,190,40,0.40)",
                          gap.Open ? "rgba(60,230,110,0.95)" : "rgba(255,190,40,0.95)");
        }

        var braking = Array.Empty<int>();
        var lines = new List<(string Text, string Color)>();
        if (Fresh(ref hudAt))
        {
            (int[] Braking, Vector3[] Gate, bool GateOpen, string[] Lines, int[] Levels) seen;
            lock (guard) seen = hud;
            braking = seen.Braking;
            if (seen.Gate.Length == 2)
            {
                var up = new Vector3(0, 1.2f, 0);
                scene.Polygon(false, new[] { seen.Gate[0], seen.Gate[1], seen.Gate[1] + up, seen.Gate[0] + up },
                              seen.GateOpen ? "rgba(60,230,110,0.30)" : "rgba(255,60,50,0.40)",
                              seen.GateOpen ? "rgba(60,230,110,0.9)" : "rgba(255,60,50,0.95)");
            }
            for (int i = 0; i < seen.Lines.Length && i < seen.Levels.Length; i++)
                if (seen.Levels[i] > 0) // grey and white lines stay in the Cross Traffic window
                    lines.Add((seen.Lines[i], seen.Levels[i] == 1 ? Amber : seen.Levels[i] == 2 ? Red : Green));
        }

        // Room to overtake on a two-way road.
        if (Fresh(ref overtakeAt))
        {
            (Vector3[] Slot, string Text, int Level) room;
            lock (guard) room = overtake;
            scene.Ribbon(room.Slot.Select(p => p with { Y = rig[0].Origin.Y + 0.2f }).ToArray(), 3f,
                         room.Level == 2 ? "rgba(255,60,50,0.40)" : "rgba(60,230,110,0.35)");
        }

        // The way the pilot has in mind while it steers itself, and what it is doing.
        if (Fresh(ref viewAt) && view is { } pilot)
        {
            if (Autonomy.Wheel.Shared.Now(Autonomy.Wheel.Time) is Autonomy.Hand.TightFit or Autonomy.Hand.BackOut or Autonomy.Hand.Arrival)
                scene.Ribbon(pilot.Path.Where((_, i) => i % 3 == 0).Take(40).Select(p => p with { Y = p.Y + 0.15f }).ToArray(), 2.2f, "rgba(60,170,255,0.38)");
            if (pilot.Headline.Length > 0) scene.Say(pilot.Headline, pilot.Blocked ? Red : Amber);
        }

        // Vehicles being braked for or warned about.
        foreach (int id in braking.Concat(Fresh(ref threatsAt) ? threats : Array.Empty<int>()))
            if (id >= 0) scene.Mark(id);

        if (Rig.CutIn != 0) scene.Say($"TRAILER CUTTING IN: {(Rig.CutIn < 0 ? "left" : "right")}", Red);
        else if (blocked[0] || blocked[1])
            scene.Say($"Blind spot: {(blocked[0] && blocked[1] ? "both sides" : blocked[0] ? "left" : "right")}", Red);
        foreach (var (text, color) in lines.Take(4)) scene.Say(text, color);
        if (Rig.OvertakeLine.Length > 0) scene.Say($"Overtake: {Rig.OvertakeLine}", White);
        if (Rig.MergeLine.Length > 0) scene.Say($"Merge: {Rig.MergeLine}", White);

        server.Send(scene.ToJson(), solids.Tiles);
    }
}
