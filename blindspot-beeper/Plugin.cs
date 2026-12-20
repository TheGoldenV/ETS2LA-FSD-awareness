using System.Diagnostics;
using System.Numerics;

using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Overlay.AR;
using ETS2LA.Shared;

namespace BlindSpotBeeper;

/// <summary>Beeps and highlights the lane when you indicate and a vehicle is in your blind spot.</summary>
public class BlindSpotBeeperPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.blindspotbeeper",
        Name = "Blind Spot Beeper",
        Description = "Beeps and shows a red zone when you indicate and a vehicle is in the blind spot of your truck or trailers. Also warns when a trailer is about to cut into a vehicle on a tight turn.",
        Version = "0.5.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    /// <summary>Other plugins can subscribe: -1 left occupied, 1 right occupied, 0 nothing.</summary>
    public const string EventName = "BlindSpotBeeper.Occupied";

    private const string RendererName = "BlindSpotBeeper";
    private const double SecondsBetweenBeeps = 1.0;
    private const uint Red = 0xFF303070;   // RRGGBBAA
    private const uint Green = 0x30E06050;

    // Built on the tick thread, drawn on the overlay thread.
    private sealed record Picture(List<Vector3[]> Quads, uint Color, Vector3 TruckPosition);
    private volatile Picture? picture;

    private readonly Stopwatch sinceBeep = new();
    private readonly TurnWatch turn = new();
    private bool rendererRegistered = false;
    private (float Heading, long Time, float Rate) turning;
    private readonly Stopwatch sinceCut = new();
    private readonly Dictionary<int, long> passing = new();   // vehicles on your right you are going by
    private int lastEvent = 0;
    private int reportedUnits = 0;
    private float reportedLength = 0f;

    public override void OnEnable()
    {
        // Left on when disabled, other plugins rely on it too.
        GameTelemetry.Current.ReadTrailerData = true;
        reportedUnits = 0;
        lastEvent = 0;
        sinceBeep.Reset();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        picture = null;
        Rig.CutIn = 0;
        if (rendererRegistered)
        {
            OverlayHandler.Current.AR?.UnregisterRenderCallback(RendererName);
            rendererRegistered = false;
        }
        Publish(0);
    }

    public override void Tick()
    {
        RegisterRenderer();

        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) { picture = null; return; }

        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { picture = null; return; }
        ReportLength(rig);
        WatchTrailer(rig, Rig.Speed(data));
        WatchPassed(rig, Rig.Speed(data), Rig.Blinker(data));

        int side = Rig.Blinker(data);
        if (turn.Update(rig[0], side)) side = 0; // a corner, or no lane there
        if (side == 0) side = Rig.HeldSide;
        if (side == 0)
        {
            // Next indication beeps straight away.
            sinceBeep.Reset();
            picture = null;
            Publish(0);
            return;
        }

        bool occupied = Rig.Occupied(rig, Rig.Speed(data), side);
        picture = new Picture(Geometry.Zones(rig, side), occupied ? Red : Green,
                              data.truckPlacement.coordinate.ToVector3());
        Publish(occupied ? side : 0);

        if (!occupied) return;
        if (sinceBeep.IsRunning && sinceBeep.Elapsed.TotalSeconds < SecondsBetweenBeeps) return;

        AudioHandler.Current.Play(DefaultAudio.SoftWarning);
        sinceBeep.Restart();
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Warning",
            Title = "Blind spot",
            Content = side < 0 ? "Vehicle on your left" : "Vehicle on your right",
            CloseAfter = 2,
        });
    }

    // On a tight turn the trailer runs inside the cab's line, whether or not you indicate.
    private void WatchTrailer(List<Unit> rig, float speed)
    {
        long now = Environment.TickCount64;
        double elapsed = (now - turning.Time) / 1000.0;
        if (elapsed >= 0.2)
        {
            float change = rig[0].Heading - turning.Heading;
            change -= MathF.Round(change);
            // Right is positive; game heading grows to the left.
            turning = (rig[0].Heading, now, elapsed > 1 ? 0f : (float)(-change * MathF.Tau / elapsed));
        }

        int side = 0;
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic != null && rig.Count > 1 && speed is > 0.5f and < 8f && MathF.Abs(turning.Rate) > 0.15f)
        {
            int inside = turning.Rate > 0 ? 1 : -1;
            float cut = Geometry.TrailerCut(Geometry.RigLength(rig), speed, turning.Rate);
            if (traffic.vehicles.Any(v => v.Position != Vector3.Zero
                    && v.trailers.Cast<BaseVehicle>().Prepend(v).Any(part => part.Position != Vector3.Zero
                        && Geometry.InTrailerSweep(rig, part.Position, part.Size.Z, inside, cut))))
                side = inside;
        }
        Rig.CutIn = side;

        if (side == 0 || (sinceCut.IsRunning && sinceCut.Elapsed.TotalSeconds < 2)) return;
        sinceCut.Restart();
        AudioHandler.Current.Play(DefaultAudio.Warning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Trailer",
            Title = "Trailer cutting in",
            Content = side < 0 ? "Vehicle on the inside, left" : "Vehicle on the inside, right",
            CloseAfter = 2,
        });
    }

    // Says when you are far enough past someone to move back to the right.
    private void WatchPassed(List<Unit> rig, float speed, int blinker)
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null || speed < 14f) { passing.Clear(); return; }

        long now = Environment.TickCount64;
        float front = rig[0].Front, rear = front - Geometry.RigLength(rig);
        bool done = false, taken = false;
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero || Rig.Oncoming(vehicle.id, rig[0])) continue;
            var (along, across) = rig[0].ToLocal(vehicle.Position);
            if (across is < 2f or > 7.5f || MathF.Abs(vehicle.Position.Y - rig[0].Origin.Y) > 3f) continue;

            float half = vehicle.Size.Z / 2;
            if (along + half >= rear - 8f && along - half <= front + 40f) taken = true; // no room there yet
            if (vehicle.speed > 5f && vehicle.speed < speed && along + half >= rear && along < front + 20f)
                passing[vehicle.id] = now;
            else if (along + half < rear - 8f && passing.Remove(vehicle.id, out long seen) && now - seen < 15000)
                done = true;
        }

        // Auto Overtake sees to this itself while it is moving you back.
        if (!done || taken || blinker != 0 || Rig.ReturnSide != 0 || Rig.Occupied(rig, speed, 1)) return;
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.MoveBack",
            Title = "Clear behind you",
            Content = "You can move back to the right",
            CloseAfter = 3,
        });
        AudioHandler.Current.Play(DefaultAudio.SoftWarning);
    }

    // Publishes and logs only when the state changes.
    private void Publish(int state)
    {
        if (state == lastEvent) return;
        lastEvent = state;
        Events.Current.Publish<int>(EventName, state);
        Rig.Report(state == 0 ? "Blind spot: clear"
                  : $"Blind spot: vehicle on the {(state < 0 ? "left" : "right")}");
    }

    private void RegisterRenderer()
    {
        // The overlay may start after the plugin, so keep trying.
        if (rendererRegistered || OverlayHandler.Current.AR == null) return;
        OverlayHandler.Current.AR.RegisterRenderCallback(new ARRenderCallback
        {
            Definition = new ARRendererDefinition { Name = RendererName },
            Render3D = Draw,
        });
        rendererRegistered = true;
    }

    private void Draw()
    {
        Picture? current = picture;
        if (current == null) return;

        // Shift by how far the truck moved since the tick, to keep the zone attached.
        Vector3 drift = CameraProvider.Current.GetCurrentData().truckPosition - current.TruckPosition;
        if (drift.Length() > 10f) drift = Vector3.Zero;

        var ar = OverlayHandler.Current.AR;
        foreach (var q in current.Quads)
            ar.Draw3DQuad(q[0] + drift, q[1] + drift, q[2] + drift, q[3] + drift, current.Color, filled: true);
    }

    // Shows the measured length when a trailer is attached or dropped.
    private void ReportLength(List<Unit> rig)
    {
        float length = Geometry.RigLength(rig);
        // The length shrinks while turning, so only a longer value updates it.
        if (rig.Count == reportedUnits && length < reportedLength + 1f) return;

        reportedUnits = rig.Count;
        reportedLength = length;
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Length",
            Title = "Rig measured",
            Content = $"About {length:F1} m, trailers: {rig.Count - 1}",
            CloseAfter = 4,
        });
    }
}
