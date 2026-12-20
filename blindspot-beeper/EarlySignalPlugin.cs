using System.Diagnostics;

using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Game.Output;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;
using ETS2LA.State;

namespace BlindSpotBeeper;

/// <summary>
///  Indicates ahead of an on-ramp or planned lane change while you drive yourself. With
///  assists on it only chimes and says so for those, since Pathfinding takes an indicator as
///  an order to change lanes. Turns on your route it does indicate for, see TurnSignal.
/// </summary>
public class EarlySignalPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.earlysignal",
        Name = "Early Signal",
        Description = "Experimental. With assists on: indicates well before turns on your route, and chimes before an on-ramp or lane change. While you drive yourself: indicates for on-ramps.",
        Version = "0.4.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private const float Reach = 80f;   // metres before the join

    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotBeeper.EarlySignal", Timeout = 0.5f };
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private double openSince = -1, goneSince = -1;
    private int ours;                  // side we switched on, until that join is behind us
    private readonly TurnSignal turn = new();

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        ours = 0;
        openSince = goneSince = -1;
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        turn.Cancel(Rig.Blinker(GameTelemetry.Current.GetCurrentData()));
    }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) return;

        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) return;

        double now = clock.Elapsed.TotalSeconds;
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);

        Merge? ahead = null;
        if (TurnWatch.Path is { } route && speed > 30f / 3.6f)
        {
            try { ahead = MergeAhead.Find(route, rig[0]); }
            catch (Exception ex) { Logger.Debug($"Early signal: could not look ahead: {ex.Message}"); }
        }

        if (ApplicationState.Current.EnableAssists)
        {
            ours = 0; // Pathfinding has the indicator now
            openSince = -1;
            turn.Step(TurnWatch.Path, rig[0], speed, blinker, now);
            Announce(ahead, rig, speed, now);
            return;
        }
        said = null;
        turn.Cancel(blinker); // assists off: it is your indicator now

        if (ours != 0)
        {
            // Wait for the join to be well behind, then switch off if nothing else has.
            if (ahead != null) goneSince = -1;
            else if (goneSince < 0) goneSince = now;
            if (goneSince >= 0 && now - goneSince > 5)
            {
                if (blinker == ours) Press(ours);
                ours = 0;
            }
            return;
        }

        float front = rig[0].Front, rear = front - Geometry.RigLength(rig);
        bool open = ahead != null && blinker == 0 && ahead.Distance <= Reach
                    && !Rig.Occupied(rig, speed, ahead.Side)
                    && MergePlanner.TimeToGap(front, rear, speed, speed, ahead.Cars) is <= 0.2f;
        if (!open) { openSince = -1; return; }
        if (openSince < 0) openSince = now;
        if (now - openSince < 0.7) return;

        ours = ahead!.Side;
        openSince = goneSince = -1;
        Press(ours);
        Rig.Report($"Early signal: {(ours < 0 ? "left" : "right")}, {ahead.Distance:F0} m before the join");
    }

    private const float NoticeReach = 150f;   // a notice may come earlier than a signal
    private string? said;                     // what the notice for this merge last read
    private double lastSeen;

    // One chime a merge; the words follow whether there is room.
    private void Announce(Merge? ahead, List<Unit> rig, float speed, double now)
    {
        if (ahead == null || ahead.Distance > NoticeReach)
        {
            if (now - lastSeen > 5) said = null;
            return;
        }
        lastSeen = now;

        float front = rig[0].Front, rear = front - Geometry.RigLength(rig);
        bool open = !Rig.Occupied(rig, speed, ahead.Side)
                    && MergePlanner.TimeToGap(front, rear, speed, speed, ahead.Cars) is <= 0.2f;
        string side = ahead.Side < 0 ? "left" : "right";
        string text = open ? "Gap is clear" : $"Traffic on your {side}";
        if (text == said) return;

        if (said == null)
        {
            AudioHandler.Current.Play(DefaultAudio.SoftWarning);
            Rig.Report($"Early signal: merge notice, {side}, {ahead.Distance:F0} m");
        }
        said = text;
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "BlindSpotBeeper.Merge",
            Title = $"Merge ahead: {side}, {ahead.Distance:F0} m",
            Content = text,
            CloseAfter = 4,
        });
    }

    // One press of the indicator stalk.
    private void Press(int side)
    {
        _ = GameOutput.Current;
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = channel,
            Properties = new ControlProperties { BooleanType = ControlBooleanType.TrueToToggle },
            Variables = side < 0 ? new ControlVariables { lblinker = true } : new ControlVariables { rblinker = true },
        });
    }
}
