using System.Diagnostics;
using System.Numerics;

using ETS2LA.Game.SDK;
using ETS2LA.Overlay.AR;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Shared;
using ETS2LA.State;

using Hexa.NET.ImGui;

namespace BlindSpotBeeper;

/// <summary>
///  While you indicate (or the hold is waiting) and the lane is blocked, eases the
///  cruise speed to line up with a gap, then restores it.
/// </summary>
public class BlindSpotMergePlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.blindspotmerge",
        Name = "Blind Spot Merge Helper",
        Description = "Experimental. Before a lane join, or when you indicate into a blocked lane, lowers cruise speed by up to 20 km/h to reach a gap, then restores it. Shows the gap on the road.",
        Version = "0.8.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private const float LaneNear = 2f;
    private const float LaneFar = 10f; // wider than the warning zone, ramps join at an angle

    private static readonly Vector4 White = new(0.9f, 0.9f, 0.9f, 1f);
    private static readonly Vector4 Green = new(0.3f, 0.95f, 0.45f, 1f);
    private static readonly Vector4 Amber = new(1f, 0.75f, 0.2f, 1f);
    private static readonly Vector4 Grey = new(0.6f, 0.6f, 0.6f, 1f);

    // Built on the tick thread, drawn on the overlay thread.
    private sealed record Panel(string Headline, Vector4 Color, string[] Lines);
    private volatile Panel? panel;
    private volatile string lastAction = "";
    private readonly Stopwatch sinceAction = new();

    private readonly MergeAssist assist = new();
    private readonly TurnWatch turn = new();

    private const string RendererName = "BlindSpotMergeGap";
    private bool rendererRegistered;
    private sealed record Slot(Vector3[] Quad, uint Color, Vector3 Truck);
    private volatile Slot? slot;
    private readonly Stopwatch clock = Stopwatch.StartNew();

    private readonly WindowDefinition window = new()
    {
        Title = "Merge Helper",
        Width = 320,
        Height = 290,
        X = 300,
        Y = 220,
        Alpha = 0.85f,
    };

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        lastAction = "";
        OverlayHandler.Current.RegisterWindow(window, Render);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Apply(assist.Stop());
        OverlayHandler.Current.UnregisterWindow(window);
        if (rendererRegistered) OverlayHandler.Current.AR?.UnregisterRenderCallback(RendererName);
        rendererRegistered = false;
        slot = null;
        Rig.Gap = null;
        panel = null;
        Rig.MergeStatus = Rig.MergeLine = "";
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) { panel = null; Rig.MergeLine = ""; return; }
        if (data.paused) return;

        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { panel = null; return; }

        RegisterRenderer();

        float speed = Rig.Speed(data);
        int side = Rig.Blinker(data);
        bool turning = turn.Update(rig[0], side);
        if (turning) side = 0;
        bool held = side == 0 && Rig.HeldSide != 0;
        if (held) side = Rig.HeldSide;

        // Auto Overtake wants back: find that gap and stay beside it.
        int back = Rig.ReturnSide;
        bool returning = back != 0 && !turning && (side == 0 || side == back);
        if (returning) side = back;

        // A join or lane change coming up counts even with no indicator yet.
        Merge? ahead = null;
        if (TurnWatch.Path is { } route && speed > 30f / 3.6f)
        {
            try { ahead = MergeAhead.Find(route, rig[0]); }
            catch (Exception ex) { Logger.Debug($"Merge helper: could not look ahead: {ex.Message}"); }
        }
        bool early = !returning && ahead != null && (side == 0 || side == ahead.Side);
        if (early) side = ahead!.Side;

        ApplicationState state = ApplicationState.Current;
        // Needs ETS2LA's cruise control to be the one on the pedals.
        bool allowed = state.EnableAssists && state.DrivingMode != DrivingMode.LaneAssistOnly;

        float front = rig[0].Front;
        float rear = front - Geometry.RigLength(rig);
        List<LaneCar> cars = side == 0 ? new() : early ? ahead!.Cars : CarsBeside(rig[0], side);

        // Blocked if something is there now, or arrives within a second at this speed.
        float? gap = MergePlanner.TimeToGap(front, rear, speed, speed, cars);
        bool blocked = side != 0 && ((!early && Rig.Occupied(rig, speed, side)) || gap is null or > 0.2f);
        // Coming back after an overtake wants more room than a lane change you ask for yourself.
        (float Offset, float Speed) goal = default;
        if (returning)
        {
            blocked = !MergePlanner.Fits(front, rear, speed, cars) || MergePlanner.Ahead(front, speed, cars)
                      || Rig.Occupied(rig, speed, side);
            goal = MergePlanner.Return(front, rear, speed, assist.Active ? assist.Ceiling : speed + 15f / 3.6f, cars);
        }

        float planned = speed;
        // Match pace only until the indicator is on; during the change itself leave the speed be.
        float pace = returning && Rig.Blinker(data) == 0 ? goal.Speed : 0f;
        Apply(assist.Step(clock.Elapsed.TotalSeconds, side, blocked, allowed,
                          state.DesiredSpeed, data.truckFloat.speedLimit, speed,
                          baseSpeed => planned = MergePlanner.ChooseSpeed(front, rear, speed, baseSpeed, cars, assist.Ceiling),
                          returning, pace), quiet: returning);

        ShowGap(data, rig, side, front, rear, speed, planned: assist.Active ? state.DesiredSpeed : speed, cars,
                returning ? ((front + rear) / 2 + goal.Offset, !blocked) : null);

        bool easing = assist.Active && state.DesiredSpeed < assist.Original - 0.1f;
        Rig.MergeStatus = easing ? $"Merge: easing to {state.DesiredSpeed * 3.6f:F0} km/h" : "";

        var (headline, color) =
              !state.EnableAssists ? ("OFF: assists are not engaged", Grey)
            : !allowed ? ("OFF: this mode leaves speed to you", Grey)
            : assist.Active && !blocked ? (returning ? "GAP BESIDE YOU: holding position" : "GAP OPEN: holding speed", Green)
            : easing ? ($"EASING to {state.DesiredSpeed * 3.6f:F0} km/h", Amber)
            : assist.Active && state.DesiredSpeed > assist.Original + 0.1f ? ($"SPEEDING UP to {state.DesiredSpeed * 3.6f:F0} km/h", Amber)
            : assist.Active ? ("BLOCKED: watching for a gap", Amber)
            : speed < 40f / 3.6f ? ("OFF: below 40 km/h", Grey)
            : turning ? ("OFF: turning, not changing lanes", Grey)
            : side == 0 ? ("READY: watching for joins", White)
            : !blocked ? ("LANE CLEAR: nothing to do", Green)
            : ("BACKED OFF: indicator off to reset", Grey);

        string signal = returning ? "moving back after overtake"
                      : early ? $"join {(side < 0 ? "left" : "right")} in {Math.Max(ahead!.Distance, 0f):F0} m"
                      : side == 0 ? "off" : (side < 0 ? "left" : "right") + (held ? " (held)" : "");
        string setSpeed = assist.Active
            ? $"Set speed: {state.DesiredSpeed * 3.6f:F0} km/h (yours {assist.Original * 3.6f:F0})"
            : $"Set speed: {state.DesiredSpeed * 3.6f:F0} km/h";
        string gapLine = side == 0 ? "Gap: -"
            : !blocked ? "Gap: open now"
            : returning ? $"Gap: {MathF.Abs(goal.Offset):F0} m {(goal.Offset < 0 ? "back" : "ahead")}"
            : MergePlanner.TimeToGap(front, rear, speed, assist.Active ? state.DesiredSpeed : speed, cars)
                  is float seconds ? $"Gap: in about {Math.Max(seconds, 0f):F0} s" : "Gap: none within 8 s";

        Rig.MergeLine = headline;
        panel = new Panel(headline, color, new[]
        {
            $"Lane change: {signal}",
            $"Speed: {speed * 3.6f:F0} km/h",
            setSpeed,
            // Counts for both sides, so you can see it is reading traffic.
            $"Cars beside: left {CarsBeside(rig[0], -1).Count}, right {CarsBeside(rig[0], 1).Count}",
            gapLine,
            Rig.PushLine.Length > 0 ? Rig.PushLine : "Queue push: not running",
            Rig.GuardLine.Length > 0 ? Rig.GuardLine : "Steering limiter: not running",
                        Rig.WrongLine.Length > 0 ? Rig.WrongLine : "Wrong side: not running",
        });
    }

    // The gap as a patch of road in the other lane: amber while it is coming, green beside you.
    private void ShowGap(GameTelemetryData data, List<Unit> rig, int side, float front, float rear, float speed,
                         float planned, List<LaneCar> cars, (float Middle, bool Open)? aim)
    {
        (float Middle, float Seconds)? found = side == 0 ? null
            : aim is { } a ? (a.Middle, a.Open ? 0f : 1f)
            : MergePlanner.Slot(front, rear, speed, planned, cars);
        if (found is not var (middle, seconds))
        {
            slot = null;
            Rig.Gap = null;
            return;
        }

        (middle, float length) = MergePlanner.Between(middle, front - rear, cars);
        bool open = seconds < 0.3f;
        Rig.Gap = new Gap(side, middle, length, open);

        float angle = rig[0].Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(MathF.Cos(angle), 0, -MathF.Sin(angle));
        Vector3 centre = rig[0].Origin + forward * middle + right * (side * 4.5f) + new Vector3(0, 0.1f, 0);
        Vector3 half = forward * (length / 2), wide = right * 1.5f;
        slot = new Slot(new[] { centre + half - wide, centre + half + wide, centre - half + wide, centre - half - wide },
                        open ? 0x30E06080u : 0xFFB02070u, data.truckPlacement.coordinate.ToVector3());
    }

    private void RegisterRenderer()
    {
        if (rendererRegistered || OverlayHandler.Current.AR == null) return;
        OverlayHandler.Current.AR.RegisterRenderCallback(new ARRenderCallback
        {
            Definition = new ARRendererDefinition { Name = RendererName },
            Render3D = DrawGap,
        });
        rendererRegistered = true;
    }

    private void DrawGap()
    {
        Slot? current = slot;
        if (current == null) return;
        // Shift by how far the truck moved since the tick.
        Vector3 drift = CameraProvider.Current.GetCurrentData().truckPosition - current.Truck;
        if (drift.Length() > 10f) drift = Vector3.Zero;
        Vector3[] q = current.Quad;
        OverlayHandler.Current.AR.Draw3DQuad(q[0] + drift, q[1] + drift, q[2] + drift, q[3] + drift, current.Color, filled: true);
    }

    private void Render()
    {
        Panel? current = panel;
        if (current == null)
        {
            ImGui.Text("Waiting for the game...");
            return;
        }

        ImGui.TextColored(current.Color, current.Headline);
        ImGui.Separator();
        foreach (string line in current.Lines)
            ImGui.Text(line);

        if (lastAction.Length > 0)
        {
            ImGui.Separator();
            ImGui.TextWrapped($"Last: {lastAction} ({sinceAction.Elapsed.TotalSeconds:F0} s ago)");
        }
    }

    internal static List<LaneCar> CarsBeside(Unit truck, int side)
    {
        var cars = new List<LaneCar>();
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return cars;

        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero || Rig.Oncoming(vehicle.id, truck)) continue;
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
            {
                if (part.Position == Vector3.Zero) continue;
                if (MathF.Abs(part.Position.Y - truck.Origin.Y) > Geometry.MaxHeightMetres) continue;

                var (along, across) = truck.ToLocal(part.Position);
                across *= side;
                if (across >= LaneNear && across <= LaneFar && MathF.Abs(along) < 150f)
                    cars.Add(new LaneCar(along, part.Size.Z, vehicle.speed));
            }
        }
        return cars;
    }

    // quiet: the speed moves a little every second while holding a gap, no pop-up for each.
    private void Apply((MergeResult Result, float SetSpeed) step, bool quiet = false)
    {
        if (step.Result == MergeResult.Nothing) return;

        string kmh = $"{step.SetSpeed * 3.6f:F0} km/h";
        if (step.Result != MergeResult.Overridden)
            ApplicationState.Current.DesiredSpeed = step.SetSpeed;

        string message = step.Result switch
        {
            MergeResult.Adjust => $"Cruise speed {kmh} to reach a gap",
            MergeResult.Restore => $"Cruise speed back to {kmh}",
            _ => "You changed the speed, leaving it to you",
        };
        lastAction = message;
        sinceAction.Restart();
        Rig.Report($"Merge helper: {message}");
        if (quiet && step.Result == MergeResult.Adjust) return;
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Merge",
            Title = "Merge helper",
            Content = message,
            CloseAfter = 3,
        });
    }
}
