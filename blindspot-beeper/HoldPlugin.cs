using System.Diagnostics;

using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;
using ETS2LA.State;

namespace BlindSpotBeeper;

/// <summary>Separate on/off switch: brakes while the lane you indicate into is occupied.</summary>
public class BlindSpotHoldPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.blindspothold",
        Name = "Blind Spot Lane Change Hold",
        Description = "Experimental. Below 60 km/h, brakes gently while a vehicle is in the lane you indicate into. It does not stop the steering. Press the throttle to override.",
        Version = "0.5.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 30f;

    private const float StartSpeed = 30f / 3.6f; // leaves slow manoeuvres alone
    private const float KeepSpeed = 15f / 3.6f;
    private const float MostSpeed = 60f / 3.6f;  // above this it never brakes (it nearly stopped you on a highway)
    private const float BrakeAmount = 0.2f; // 0.3 braked a truck from 96 km/h nearly to a stop in 3 s
    private const double EaseSeconds = 1.2;      // time to build up to it
    private double brakeStarted;

    private readonly HoldLogic logic = new();
    private readonly TurnWatch turn = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private bool braking;
    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotHold.Brake", Timeout = 0.3f };

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        logic.Reset();
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        SetBrake(false, default!);
        logic.Reset();
        Rig.HeldSide = 0;
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) return;

        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        List<Unit> rig = Rig.Read(data);
        if (rig.Count > 0 && turn.Update(rig[0], blinker)) blinker = 0;

        // Only while ETS2LA is steering.
        bool allowed = ApplicationState.Current.EnableAssists
                       && ApplicationState.Current.DrivingMode != DrivingMode.AdaptiveCruiseControlOnly
                       && speed >= (logic.HeldSide == 0 ? StartSpeed : KeepSpeed)
                       // Faster, a gap is not braked for: lane guard holds the lane change back instead.
                       && (logic.HeldSide != 0 || speed <= MostSpeed)
                       // Moving back after an overtake, the merge helper has the speed.
                       && !(blinker != 0 && blinker == Rig.ReturnSide);

        // A vehicle faster than you is gone by itself, and braking only keeps it beside you.
        if (logic.HeldSide == 0) heldFrom = speed;
        var (result, side) = logic.Step(clock.Elapsed.TotalSeconds, blinker, allowed,
                                        Rig.YourThrottle(data) > 0.5f,
                                        s => Rig.Occupied(rig, speed, s, heldFrom + 1.5f, comingUp: false) && !NoLane(rig, s),
                                        slowed: (heldFrom - speed) * 3.6f);
        Rig.HeldSide = logic.HeldSide;
        SetBrake(logic.HeldSide != 0, data);

        string where = side < 0 ? "left" : "right";
        switch (result)
        {
            case HoldResult.Start:
                Report("Braking for a gap", $"Vehicle on your {where}. Press the throttle to override.");
                break;
            case HoldResult.Clear:
                Report("Gap is clear", "Brake released.");
                break;
            case HoldResult.GaveUp:
                Report("Still blocked", $"Brake released after 8 s. Watch your {where}.");
                break;
            case HoldResult.Slowed:
                Report("Brake released", $"Slowed {HoldLogic.MostSlowed:F0} km/h and still blocked: stay in lane. Watch your {where}.");
                break;
            case HoldResult.Overridden:
                Report("Brake released", "You pressed the throttle.");
                break;
            case HoldResult.Released:
                Rig.Report("Blind spot hold: Brake released");
                break;
        }
    }

    private float heldFrom;        // your speed when the hold began

    // Already as far over as the road goes: nothing to make room for.
    private static bool NoLane(List<Unit> rig, int side)
    {
        if (rig.Count == 0 || TurnWatch.Path is not { } route) return false;
        try { return TurnWatch.LaneBeside(route, rig[0], side) == false; }
        catch { return false; }
    }

    private void SetBrake(bool on, GameTelemetryData data)
    {
        if (on && !braking) brakeStarted = clock.Elapsed.TotalSeconds;
        if (on)
        {
            float eased = (float)Math.Min(1, (clock.Elapsed.TotalSeconds - brakeStarted) / EaseSeconds);
            Pedal.Brake(channel, 0.05f + (BrakeAmount - 0.05f) * eased, data);
        }
        else if (braking) Pedal.Release(channel);
        braking = on;
    }

    private static void Report(string title, string content)
    {
        Rig.Report($"Blind spot hold: {title}. {content}");
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Hold",
            Title = title,
            Content = content,
            CloseAfter = 3,
        });
    }
}
