using System.Diagnostics;
using System.Numerics;

using Autonomy;
using BlindSpotBeeper;
using ETS2LA.Audio;
using ETS2LA.Backend.Events;
using ETS2LA.Game.Data;
using ETS2LA.Game.Output;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Overlay;
using ETS2LA.Overlay.AR;
using ETS2LA.Shared;
using ETS2LA.State;
using Hexa.NET.ImGui;
using PathLib;
using TruckLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace CrossTraffic;

/// <summary>Window showing the junction ahead, who has priority, and what is coming.</summary>
public partial class CrossTrafficPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.crosstraffic",
        Name = "Cross Traffic Assist",
        Description = "Experimental. Collision warning and emergency braking, also while you drive yourself. With Pathfinding on it also shows junction priority and brakes where you must give way.",
        Version = "0.12.0",
        AuthorName = "TheGoldenV",
        DependsOn = new List<PluginDependency> { new() { Id = "tumppi066.pathlib" } }
    };

    public override float TickRate => 10f;

    private const float LookAhead = 140f;
    private const float Step = 2f;

    private static readonly Vector4 White = new(0.9f, 0.9f, 0.9f, 1f);
    private static readonly Vector4 Green = new(0.3f, 0.95f, 0.45f, 1f);
    private static readonly Vector4 Amber = new(1f, 0.75f, 0.2f, 1f);
    private static readonly Vector4 Red = new(1f, 0.3f, 0.25f, 1f);
    private static readonly Vector4 Grey = new(0.6f, 0.6f, 0.6f, 1f);

    private readonly record struct Line(string Text, Vector4 Color);
    private volatile Line[]? panel;
    private volatile PlannedPathData? path;

    private readonly Tracker tracker = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private double warnedAt = -10;
    private string lastLogged = "";
    private int junctionPieces, misplaced;

    private readonly Braking yielding = new();
    private readonly Steady steady = new();
    private readonly Aeb aeb = new();
    private readonly List<Body> bodies = new();
    private (float Heading, double Time, float Rate) turning;
    private (float Height, double Time, float Rate) climbing;
    private bool liveLights;       // the game is reporting lights, so trust that over junction files
    private Dictionary<string, SignKind>? signTable;
    private (Vector3 At, List<RoadSign> Signs) nearby = (default, new());
    private (Vector3 At, Vector3 Heading, SignKind Kind) remembered;
    private float lastDistance;
    private float junctionAhead = 999f;   // m to the next junction on the route this tick, 999 if none
    private readonly ControlChannelDefinition channel = new() { Id = "CrossTraffic.Brake", Timeout = 0.5f };
    private double headOnSince = -1;
    private float brake;           // strongest brake asked for this tick
    private float creep;           // throttle for inching up to or into a junction
    private bool wasBraking;
    private const string RendererName = "CrossTrafficBraked";
    private bool rendererRegistered;
    private volatile int[] boxed = Array.Empty<int>();   // vehicles to put a red box on
    private double boxedUntil;
    private readonly HashSet<int> brakingFor = new();
    private readonly LaneWays ways = new();                                   // which way lanes may be driven, learnt from traffic
    private readonly Dictionary<Vector3[], int> kinds = new();                // what each lane line is, for that
    private string waysTold = "";
    private double votedAt, bendAt;
    private readonly OncomingBeside beside = new();
    private readonly WrongWay wrongWay = new();
    private double wrongWayAt = -100;
    private readonly SignalWatch signals = new();
    private readonly TurnDesire desire = new();
    private readonly ControlChannelDefinition desireChannel = new() { Id = "CrossTraffic.TurnDesire", Timeout = 0.5f };
    private readonly RouteTrust trust = new();
    private bool distrusted;
    private double slowToldAt = -100;
    private int blinkTold;
    private double pushedAt = -100, bendWarnedAt = -100, guideNagAt, tollNagAt = -100;
    private float bendLimit = 999f, bendBefore = 999f;
    private readonly ReverseGuard rollback = new();
    private string creepWhy = "";
    private readonly Dictionary<ulong, List<Vector3[]>> laneLines = new();
    private (Vector3 At, List<Vector3[]> Lines) lanesAround = (default, new());
    private readonly Dictionary<Vector3[], Strip> strips = new();        // the emergency lane beside a road's outer lane
    private readonly HashSet<Vector3[]> hidden = new();                  // lanes of roads the game hides and sends no traffic on
    private readonly Dictionary<string, (float Right, float Left)> spaces = new();
    private List<Strip> stripsNear = new();
    private List<Vector3[]> hiddenNear = new(), closedNow = new(), openLanes = new(), lanesOpen = new();
    private List<Vector3[]>? openOf;
    private readonly Dictionary<Vector3[], Vector3[]> centres = new();   // road middle beside each two-way road lane
    private bool halfOver;          // your truck is at least half into the other direction
    private readonly Calm calm = new();
    private readonly Diary diary = new();
    private Seen seen;              // what the last tick saw
    private readonly Toll toll = new();
    private readonly ControlChannelDefinition enter = new() { Id = "CrossTraffic.Activate", Timeout = 0.5f };
    private volatile Vector3[]? gateLine;   // across the barrier ahead, for the road overlay
    private uint gateColor;
    private string gateSeen = "";
    private bool bobtail;           // no trailer
    private int pacedId = -1;
    private float oncomingPace;
    private double jamSince = -1, easeMutedUntil;
    private int jamId;
    private Vector3[][] roadLines = Array.Empty<Vector3[]>();   // for the blind spot window's map
    private string why = "";
    private readonly Dictionary<ParsedPrefab, Ring?> rings = new();

    // Lane geometry per junction, built once.
    private readonly Dictionary<ParsedPrefab, List<Lane>> lanesByPrefab = new();

    private readonly WindowDefinition window = new()
    {
        Title = "Cross Traffic",
        Width = 360,
        Height = 270,
        X = 300,
        Y = 470,
        Alpha = 0.85f,
    };

    // What has to work at once the first time it is needed.
    private static readonly Type[] Emergency = { typeof(CrossTrafficPlugin), typeof(Alone), typeof(LanePath), typeof(LaneKeep), typeof(SteerGuard), typeof(ObstacleField), typeof(Aeb), typeof(Recovery), typeof(BackOut), typeof(BackDrive) };

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        Warm.Up(Emergency);
        Events.Current.Subscribe<PlannedPathData>("Pathfinding.PlannedPathData", OnPath);
        Events.Current.Subscribe<string>("Tgv.Note", OnNote);
        try { Events.Current.Subscribe<ETS2LA.Game.SDK.NavigationData>(ETS2LA.Game.SDK.NavigationProvider.Current.EventString, OnNavigation); }
        catch (Exception e) { Logger.Warn($"Cross traffic: no GPS route: {e.Message}"); }
        Events.Current.Subscribe<ControlEvent>(GameOutput.Current.EventString, OnControl);
        RecordStart();
        OverlayHandler.Current.RegisterWindow(window, Render);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        Rig.PushLine = Rig.GuardLine = Rig.WrongLine = "";
        base.OnDisable();
        LetGo();
        // Switched off mid-steer: the game keeps the last steering it was sent, so send 0.
        if (laneKeep.Now != LaneKeep.State.Off)
            Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
            {
                ChannelDefinition = steerChannel,
                Properties = new ControlProperties(),
                Variables = new ControlVariables { steering = 0f },
            });
        laneKeep.Reset();
        LeaveShoulder();
        if (tollGuide.Now != TollGuide.State.Off) SendSteer(tollChannel, 0f, 100f);
        WheelBack();
        tollGuide = new TollGuide();
        Events.Current.Unsubscribe<string>("Tgv.Note", OnNote);
        try { Events.Current.Unsubscribe<ETS2LA.Game.SDK.NavigationData>(ETS2LA.Game.SDK.NavigationProvider.Current.EventString, OnNavigation); } catch { }
        Events.Current.Unsubscribe<ControlEvent>(GameOutput.Current.EventString, OnControl);
        diary.Reset();
        RecordStop();
        Events.Current.Unsubscribe<PlannedPathData>("Pathfinding.PlannedPathData", OnPath);
        OverlayHandler.Current.UnregisterWindow(window);
        if (rendererRegistered) OverlayHandler.Current.AR?.UnregisterRenderCallback(RendererName);
        rendererRegistered = false;
        boxed = Array.Empty<int>();
        laneLines.Clear();
        centres.Clear();
        driven.Clear();
        strips.Clear();
        hidden.Clear();
        lanesAround = (default, new());
        lanesByPrefab.Clear();
        rings.Clear();
        signTable = null;
        nearby = (default, new());
        remembered = default;
        path = null;
        panel = null;
    }

    private void OnPath(PlannedPathData data) => path = data;

    private void OnNote(string text)
    {
        bool kept = false;
        RecordHeard(text, ref kept);
        if (!kept) diary.Heard(text);
    }

    // For a more thorough record than the diary, in a file of its own (see "personal" in the project file). Not there: nothing is called.
    partial void RecordStart();
    partial void RecordStop();
    partial void RecordPause();
    partial void RecordNow(string why);
    partial void RecordHeard(string text, ref bool kept);
    partial void RecordTick(double now, GameTelemetryData data, List<Unit> rig, float brake, float creep, string why, string[] panel, IEnumerable<Body> bodies, ref bool kept);

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) { LetGo(); LeaveShoulder(); panel = null; diary.Reset(); RecordPause(); return; }
        if (data.paused) { diary.Reset(); RecordPause(); return; } // you may never unpause

        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { LetGo(); LeaveShoulder(); panel = null; return; }

        Vector3 truck = data.truckPlacement.coordinate.ToVector3();
        float speed = Rig.Speed(data);
        List<Mover> movers = ReadMovers(truck);
        NoteLiveLights();
        RegisterRenderer();
        brakingFor.Clear();

        var lines = new List<Line>();
        brake = creep = 0f;
        junctionWas = junctionAhead;
        junctionAhead = 999f;
        bobtail = rig.Count == 1;
        AddCollision(lines, data, rig[0], Geometry.RigLength(rig));

        PlannedPathData? planned = path;
        List<RoutePoint>? sampled = planned is { HasError: false } ? SampleRoute(planned, truck) : null;
        AddToll(lines, data, rig[0], sampled);
        GuideToll(lines, data, rig[0], sampled, Geometry.RigLength(rig));
        if (planned == null || planned.HasError || planned.PlannedPath.Count == 0)
        {
            Yield(data, false, -100f);
            lines.Add(new Line("No route: junction help is off", Grey));
            RouteLost(lines, data);
        }
        else
        {
            routeAt = clock.Elapsed.TotalSeconds;
            lostWarned = false;
            List<RoutePoint> route = SampleRoute(planned, truck);
            Crossing? crossing = NextCrossing(planned, route, rig[0].Front);
            if (crossing == null)
            {
                Yield(data, false, lastDistance); // a brief dropout does not let go
                lines.Add(new Line("No intersection ahead", Grey));
                // Helps tell "nothing there" apart from "could not read it".
                lines.Add(new Line($"Junction pieces on route: {junctionPieces}", Grey));
                if (misplaced > 0)
                    lines.Add(new Line($"Could not place {misplaced} junction(s) on the map", Red));
            }
            else
            {
                AddCrossing(lines, crossing, route, movers, data, Geometry.RigLength(rig), rig[0].Front);
            }

            AddHeadOn(lines, route, movers, rig[0].Front, data, Rig.Blinker(data));
        }
        SlowForBends(lines, data, rig[0], planned, speed);
        Obey(lines, data, speed, rig[0].Front);
        AgainstTraffic(lines, data, speed);

        GuardLimit(data);
        KeepLane(lines, data, rig, planned, sampled, speed);
        PushQueue(lines, data, rig[0], speed, Geometry.RigLength(rig));
        if (!evade.Active) GuardSteering(lines, data, rig[0], speed);
        HoldRoute(lines, data, planned is { HasError: false, PlannedPath.Count: > 0 } && !alone.Now, speed);
        bool hitNow = AfterHit(lines, data, rig.Count, speed);
        Rescue rescue = Recover(lines, data, rig, planned, speed, hitNow);
        rescue = GetBack(lines, data, rig, speed, hitNow, rescue);
        waits = Waiting(rescue.Owns, rig[0], speed);
        // Backing up to get round something solid: the autonomy part says how, the pedals and gears are here.
        bool backing = !rescue.Owns && Allowed && BackOrder.Now is { } asked && asked.Fresh(Wheel.Time);
        if (backing)
        {
            var o = BackOrder.Now!;
            if (o.Reverse) Press(reverseKey, new ControlVariables { gearreverse = true });
            if (o.Drive) Press(driveKey, new ControlVariables { geardrive = true });
            rescue = new Rescue(o.Brake, o.Throttle, false, false, true, o.Panel, null);
            lines.Insert(0, new Line(o.Panel, Amber));
        }
        if (rescue.Owns) brake = creep = 0f;
        else if (evade.Active) (brake, creep, why) = (evadeBrake, 0f, "swerving");   // full braking would leave the tyres nothing to steer with
        // Going backwards unasked beats everything but our own backing off.
        var roll = rollback.Step(new ReverseGuard.View(clock.Elapsed.TotalSeconds, Allowed && FsdAwareness.Switches.RollBack, rescue.Owns,
            data.truckInt.gear, speed, Rig.YourThrottle(data), data.truckFloat.gameThrottle, new Vector2(truck.X, truck.Z), Ahead2(rig[0])));
        if (roll.Drive) Press(driveKey, new ControlVariables { geardrive = true });
        if (roll.Note != null)
        {
            Rig.Report($"Cross traffic: {roll.Note}");
            AudioHandler.Current.Play(DefaultAudio.Warning);
        }
        if (roll.Panel != null) lines.Insert(0, new Line(roll.Panel, Red));

        double time = clock.Elapsed.TotalSeconds;
        if (brake > 0f && brakingFor.Count > 0)
        {
            boxed = brakingFor.ToArray();
            boxedUntil = time + 1.5; // long enough to see which one it was
        }
        else if (time > boxedUntil) boxed = Array.Empty<int>();

        Rig.PedalWhy = rollback.Active ? "rolling backwards" : rescue.Owns ? rescue.Panel?.ToLowerInvariant() ?? "crash recovery"
                     : brake > 0f ? why.TrimStart() : creep > 0f ? creepWhy : "";
        if (rollback.Active)
        {
            wasBraking = true;
            Pedal.Hold(channel, roll.Brake);
        }
        else if (rescue.Owns)
        {
            // Backing off after a crash: the only one at the pedals.
            wasBraking = true;
            if (rescue.Throttle > 0f) Pedal.Drive(channel, rescue.Throttle, 50f);
            else if (backing) Pedal.Hold(channel, rescue.Brake);      // in reverse too
            else Pedal.Brake(channel, rescue.Brake, data);
        }
        else if (brake > 0f)
        {
            if (!wasBraking) Logger.Info($"Cross traffic: braking {brake:F2} at {speed * 3.6f:F0} km/h, {why}");
            wasBraking = true;
            Pedal.Brake(channel, brake, data);
            lines.Insert(0, brake < 0.1f ? new Line("EASING OFF (throttle to override)", Amber) : new Line("BRAKING (throttle to override)", Red));
        }
        else if (creep > 0f)
        {
            wasBraking = true; // so it is released afterwards
            Pedal.Brake(channel, -creep, data);
            lines.Insert(0, new Line("INCHING FORWARD (your brake works)", Amber));
        }
        else
        {
            LetGo();
        }
        panel = lines.ToArray();
        // For the visualization overlay, which is in the other plugin file.
        Events.Current.Publish<(int[], Vector3[], bool, string[], int[])>("CrossTraffic.Hud",
            (boxed, gateLine ?? Array.Empty<Vector3>(), gateColor == 0x30FF30FF,
             lines.Select(l => l.Text).ToArray(),
             lines.Select(l => l.Color == Red ? 2 : l.Color == Amber ? 1 : l.Color == Green ? 3 : 0).ToArray()));
        // Standing for no known reason: a way round what is in the way may only be back on the route much further on.
        if (MathF.Abs(speed) > 0.5f || waits != "") furtherAt = -100;
        else if (time - furtherAt > 1) { furtherAt = time; further = planned is { HasError: false, PlannedPath.Count: > 0 } ? SampleRoute(planned, truck, 280f) : null; }
        TellFacts(sampled, rig[0], speed);
        bool recorded = false;
        string[] shown = lines.Select(l => l.Text).ToArray();
        RecordTick(time, data, rig, brake, creep, brake > 0f ? why : "", shown, bodies, ref recorded);
        if (!recorded) diary.Tick(time, data, rig, seen.Hit, path, brake, brake > 0f ? why : "", shown, bodies);
    }

    // For the autonomy part, which plans on its own thread.
    private string waits = "";
    private List<RoutePoint>? further;
    private double furtherAt = -100;
    private float freeBehind = 99f;
    private bool comingBehind;

    // What it stands for that will pass by itself. Empty: nothing but what the scan may show.
    private string Waiting(bool busy, Unit truck, float speed)
    {
        if (busy || recovery.Now != Recovery.Phase.Idle || wrongSide.Now != WrongSide.Phase.Idle) return "getting out of a crash";
        if (push.Now != QueuePush.State.Idle || evade.Active || shoulder.Active) return "another helper";
        var wish = Wish.Now;
        if (brake > 0f && !(wish.Fresh(Wheel.Time) && why == wish.Why)) return why.Trim();
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);
        Vector3 front = truck.Origin + forward * truck.Front;
        foreach (var b in bodies)
        {
            Vector3 d = b.Position - front;
            float gap = Vector3.Dot(d, forward) - b.Length / 2f;
            if (gap is > -4f and < 12f && MathF.Abs(Vector3.Dot(d, right)) < 2.6f && MathF.Abs(d.Y) < 4f) return "somebody ahead";
        }
        return LightsAhead(front, forward, 40f).Lit ? "a traffic light" : "";
    }

    private void TellFacts(List<RoutePoint>? route, Unit truck, float speed)
    {
        var lane = seen.Lane;
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);
        Vector3 front = truck.Origin + forward * truck.Front;
        var sight = LaneSight.Of(lane, front, forward, speed);
        var others = new List<RoadUser>();
        foreach (var b in bodies)
        {
            Vector3 d = b.Position - front;
            float ahead = Vector3.Dot(d, forward);
            if (MathF.Abs(d.Y) > 6f || ahead is < -120f or > 250f) continue;
            var spot = ahead > 5f ? lane?.Locate(b.Position) : null;
            others.Add(new RoadUser(b.Id, spot?.Along ?? ahead, spot?.Side ?? Vector3.Dot(d, right) + (lane == null ? 0f : sight.Offset), Vector3.Dot(b.Velocity, forward), b.Length));
        }
        int changing = 0;
        try { if (path?.PlannedPath.FirstOrDefault() is { targetLaneIndex: not 0 } item) changing = Geometry.Change(item.laneIndex, item.targetLaneIndex, (int)item.direction).Side; }
        catch { } // the path can change under us
        Facts.Now = new Facts
    {
        Time = Wheel.Time,
        // Not while the green line, your turn or the emergency lane is followed instead of it.
        Route = routeNow && route != null ? route.Select(p => p.Position).ToArray() : Array.Empty<Vector3>(),
        Lane = seen.Lane?.Points.ToArray() ?? Array.Empty<Vector3>(),
        Gps = gpsNodes,
        NearDestination = NearDestination,
        Gain = GainAt(speed) ?? wheelGain.Value,
        Curvature = turning.Rate / MathF.Max(speed, 1f),
        YouSteer = steerHeld,
        Standing = standing,
        Junction = junctionAhead,
        Others = others.ToArray(),
        Bend = sight.Bend,
        Off = lane == null ? 99f : sight.Offset,
        Heading = sight.Heading,
        Opposite = halfOver || Rig.PassingOpposite,
        Changing = changing,
        Waits = waits,
        Further = routeNow && furtherAt > 0 && further != null ? further.Select(p => p.Position).ToArray() : Array.Empty<Vector3>(),
        Behind = freeBehind,
        Approaching = comingBehind,
    };
    }
    private (Vector3 At, float ToEnd)[] gpsNodes = Array.Empty<(Vector3, float)>();
    private Box[] standing = Array.Empty<Box>();

    // Corners of a vehicle on the ground, the first and the last one along its length.
    private static Box BoxOf(IReadOnlyList<Vector3> c)
    {
        Vector2 a = new(c[0].X, c[0].Z), b = new(c[1].X, c[1].Z), d = new(c[3].X, c[3].Z), length = d - a;
        float along = length.Length();
        return new Box((a + b + d + new Vector2(c[2].X, c[2].Z)) / 4f, along > 0.1f ? length / along : Vector2.UnitY, along / 2f, Vector2.Distance(a, b) / 2f);
    }

    private float lastDamage = -1;
    private int lastRig;
    private double stopAfterHit = -1;

    // A hit with the assists driving: cruise control knows nothing of it and keeps the throttle
    // down while the truck bounces along the barrier. Bring it to a stop, firmly but not so hard
    // a heavy rig jackknifes. New damage only: a speed jump alone can be the telemetry.
    private bool AfterHit(List<Line> lines, GameTelemetryData data, int rigCount, float speed)
    {
        double now = clock.Elapsed.TotalSeconds;
        float damage = Diary.Damage(data);
        bool hitNow = lastDamage >= 0 && rigCount == lastRig && damage - lastDamage > 0.005f;
        (lastDamage, lastRig) = (damage, rigCount);
        if (hitNow && Allowed && speed > 15f / 3.6f)
        {
            if (stopAfterHit < 0)
            {
                Rig.Report($"Cross traffic: hit at {speed * 3.6f:F0} km/h with the assists on, stopping");
                AudioHandler.Current.Play(DefaultAudio.Warning);
            }
            stopAfterHit = now;
        }
        if (stopAfterHit < 0) return hitNow;
        if (!Allowed || speed < 1f || Rig.YourThrottle(data) > 0.9f || now - stopAfterHit > 15)
        {
            stopAfterHit = -1;
            return hitNow;
        }
        brake = MathF.Max(brake, speed > 60f / 3.6f ? 0.4f : 0.55f);
        why = "stopping after a hit";
        lines.Add(new Line("HIT: stopping the truck", Red));
        return hitNow;
    }

    private TollGuide tollGuide = new();
    private readonly ControlChannelDefinition tollChannel = new() { Id = "CrossTraffic.TollGuide", Timeout = 0.15f };

    // Map mods put the route off the real booths: steer by the barrier posts the game reports.
    private void GuideToll(List<Line> lines, GameTelemetryData data, Unit truck, List<RoutePoint>? route, float rigLength)
    {
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector2(-MathF.Sin(angle), -MathF.Cos(angle));
        var front3 = truck.Origin + new Vector3(forward.X, 0, forward.Y) * truck.Front;
        var front = new Vector2(front3.X, front3.Z);
        var posts = new List<Post>();
        foreach (var light in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? Array.Empty<ETS2LA.Game.SDK.Semaphore>())
        {
            if (light.type != ETS2LA.Game.SDK.SemaphoreType.GATE || light.position == Vector3.Zero) continue;
            Vector3 at = light.GetWorldCoordinates();
            if (MathF.Abs(at.Y - truck.Origin.Y) > 8f || Vector2.Distance(new(at.X, at.Z), front) > 160f) continue;
            posts.Add(new Post(light.id, new Vector2(at.X, at.Z), Toll.State(light.state)));
        }
        float speed = Rig.Speed(data);
        // Your steering keys come as single taps: one tap is not taking over. Held or tapped for
        // half a second within a second is (it let go at the first tap on 11 Dec, before it had steered).
        double tNow = clock.Elapsed.TotalSeconds, dtSteer = Math.Clamp(tNow - steerSeenAt, 0, 0.3);
        steerSeenAt = tNow;
        steerHeld = YourWheel.Steers(data.truckFloat.userSteer, data.truckFloat.gameSteer, Wheel.Shared.Sent(Wheel.Time) ?? Asked(tNow) ?? 0f) ? steerHeld + (float)dtSteer : MathF.Max(0f, steerHeld - (float)dtSteer * 0.5f);
        GpsAhead(new Vector3(front.X, truck.Origin.Y, front.Y)); // keeps the distance to the destination current
        var r = tollGuide.Step(new GuideView(tNow, Allowed && !Outranked(Hand.TollGuide) && desire.Now != TurnDesire.State.Going && laneKeep.Now == LaneKeep.State.Off && !NearDestination,
            FsdAwareness.Switches.TollGuide, speed, GainAt(speed), steerHeld > 0.5f,
            front, forward, rigLength, turning.Rate / MathF.Max(speed, 1f), posts,
            route?.Select(p => new Vector2(p.Position.X, p.Position.Z)).ToList()));
        if (r.Steer is float steer) SendSteer(tollChannel, steer, 100f); // above lane assist (weight 1)
        // Once a second while it steers: what it sends and what the game shows, to see it take hold.
        if (tollGuide.Now == TollGuide.State.On && tNow - guideToldAt >= (MathF.Abs(speed) < 0.3f ? 60 : 1))
        {
            guideToldAt = tNow;
            Rig.Report($"Toll guide: sending {tollGuide.Steer:+0.000;-0.000}, game wheel {data.truckFloat.gameSteer:+0.00;-0.00}, "
                       + $"{tollGuide.Side:+0.0;-0.0} m right of the booth line, heading {tollGuide.Heading * 180f / MathF.PI:+0;-0}°");
        }
        // Standing in a booth with nothing happening: nobody may be at the desk.
        if (tollGuide.Now != TollGuide.State.On || MathF.Abs(speed) > 0.3f) guideNagAt = tNow + 90;
        else if (tNow > guideNagAt)
        {
            guideNagAt = tNow + 120;
            AudioHandler.Current.Play(DefaultAudio.Warning);
            Rig.Report("Toll guide: standing in the booth for a while now, have a look");
        }
        float y = truck.Origin.Y + 0.2f;
        Events.Current.Publish<(Vector3[], bool)>("CrossTraffic.Guide",
            (r.Line?.Select(p => new Vector3(p.X, y, p.Y)).ToArray() ?? Array.Empty<Vector3>(), r.Steering));
        Events.Current.Publish<Vector3[]>("CrossTraffic.Route", route?.Select(p => p.Position).ToArray() ?? Array.Empty<Vector3>());
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, r.Panel.StartsWith("STEER") ? Red : Amber));
        if (r.Note != null)
        {
            Rig.Report($"Toll guide: {r.Note["Toll guide: ".Length..]}");
            if (r.Panel?.StartsWith("STEER") == true) AudioHandler.Current.Play(DefaultAudio.Warning);
        }
    }

    private void SendSteer(ControlChannelDefinition channel, float steer, float weight = 1f)
    {
        if (!Wheel.Shared.Take(HandOf(channel), Wheel.Time, steer)) return;      // a stronger one is steering
        _ = GameOutput.Current;
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = channel,
            Properties = new ControlProperties { Weight = weight },
            Variables = new ControlVariables { steering = steer },
        });
    }

    private Hand HandOf(ControlChannelDefinition c) => c == evadeChannel ? Hand.Swerve : c == wrongChannel ? Hand.WrongSide : c == tollChannel ? Hand.TollGuide
        : c == pushChannel ? Hand.QueuePush : c == guardChannel ? Hand.SteerGuard : Hand.LaneKeep;
    private static bool Outranked(Hand who) => Wheel.Shared.Above(who, Wheel.Time);

    private readonly SteerLearner learner = new();
    // Once lane assist has steered a while (so steering works at all), the measured answer of the wheel.
    private float? GainAt(float speed) => learner.GainAt(speed) == null ? null : wheelGain.Value;
    private readonly LaneKeep laneKeep = new();
    private readonly ControlChannelDefinition steerChannel = new() { Id = "CrossTraffic.LaneKeep", Timeout = 0.15f };
    private double routeSeenAt = -100;
    private bool routeNow;
    private double wallSince = -1;
    private readonly HeldLine heldLine = new();
    private int keepBlink;
    private double keepBlinkAt = -100;

    // What lane assist asks for, also while something stronger has the wheel. Null: nothing for 0.3 s.
    private volatile Tuple<double, float>? askedBox;
    private (double T, float S) asked { set => askedBox = Tuple.Create(value.T, value.S); }
    private float? Asked(double now) => askedBox is { } a && now - a.Item1 < 0.3 ? a.Item2 : null;

    // What lane assist sends, to learn how the truck answers it.
    private void OnControl(ControlEvent e)
    {
        try
        {
            if (e.ChannelDefinition?.Id == "LaneAssist.SteeringCorrection" && e.Variables?.steering is float s)
            {
                learner.Sent(clock.Elapsed.TotalSeconds, s);
                asked = (clock.Elapsed.TotalSeconds, s);
                if (s != 0f) askedLast = clock.Elapsed.TotalSeconds;
            }
        }
        catch { } // never break the bus
    }

    // Pathfinding drops the route where it cannot read a junction (map mods): lane assist then
    // stops steering. Follow the map's lane meanwhile, for a few seconds at most.
    private bool wasGoing, swinging, routeChanging;
    private float? closedAhead, wallAhead;
    private double closedToldAt = -100;
    private List<Vector3>? routePoints;
    private double youSteeredAt = -100;
    private readonly Swing swing = new();
    private readonly WheelGain wheelGain = new();
    private double noRoomAt = -100, noRoomSince = -1;

    private SwingPlan? PlanRig(LanePath lane, List<Unit> rig, Vector3 front, Vector3 forward, float speed, float wheel)
    {
        Unit truck = rig[0];
        static Vector2 On(Unit u, float along) => new Vector2(u.Origin.X, u.Origin.Z) + Ahead2(u) * along;
        var tows = new List<Tow>();
        for (int i = 1; i < rig.Count; i++)
        {
            float length = rig[i].Hook - rig[i].Axle;
            if (length < 1f) continue;                              // a dolly right over its hitch
            // Back to the next one's hitch, measured where that is now.
            float back = i + 1 < rig.Count ? MathF.Max(Vector2.Distance(On(rig[i], rig[i].Axle), On(rig[i + 1], rig[i + 1].Hook)), 0f) : 0f;
            tows.Add(new Tow(On(rig[i], rig[i].Axle), length, back));
        }
        // Three quarters of the sideways force a loaded trailer stands, and never quite full lock.
        float gain = MathF.Abs(wheelGain.Value), most = MathF.Min(0.95f * gain, 2.5f / MathF.Max(speed * speed, 1f));
        bool twoWay = Rig.OncomingLeft || RoadHelp.OverLine(lanesAround.Lines.Where(centres.ContainsKey).Select(l => (l, centres[l])), front, forward) is { Left: < 1.5f and > -1.5f };
        return swing.Plan(lane, new SwingView(new Vector2(front.X, front.Z), new Vector2(forward.X, forward.Z), speed,
            wheel * wheelGain.Value, truck.Front - truck.Axle, truck.Hook - truck.Axle, tows, most, LaneKeep.RateAt(speed) * gain, twoWay ? 0.9f : 1.8f));
    }

    // Slow enough for the corner the plan drives, and a word when the trailer will not make it.
    private void MindTrailer(List<Line> lines, GameTelemetryData data, SwingPlan plan, float speed)
    {
        double now = clock.Elapsed.TotalSeconds;
        float limit = MathF.Max(MathF.Sqrt(1.6f / MathF.Max(plan.Tightest, 0.005f)), 2.8f);
        if (BendSpeed.Brake(speed, limit) is > 0f and var slow)
        {
            brake = MathF.Max(brake, slow);
            why = $"slowing to {limit * 3.6f:F0} km/h so the trailer follows";
        }
        if (!plan.NoRoom) { noRoomSince = -1; return; }
        if (noRoomSince < 0) noRoomSince = now;
        if (now - noRoomSince < 0.7) return;
        lines.Insert(0, new Line($"TRAILER: no room, it would cut {MathF.Abs(plan.Trailer):F1} m {(plan.Trailer < 0 ? "left" : "right")}. Take over", Red));
        if (now - noRoomAt > 20)
        {
            noRoomAt = now;
            AudioHandler.Current.Play(DefaultAudio.Warning);
            Rig.Report($"Cross traffic: the trailer would cut {MathF.Abs(plan.Trailer):F1} m {(plan.Trailer < 0 ? "left" : "right")} of the lane even the best way: stopping, back up or steer yourself");
        }
        if (Rig.YourThrottle(data) > 0.9f) return;
        brake = MathF.Max(brake, 0.25f);
        why = "no room for the trailer";
    }


    private static Vector2 Ahead2(Unit truck) => new(-MathF.Sin(truck.Heading * MathF.Tau), -MathF.Cos(truck.Heading * MathF.Tau));

    private int WayOf(Vector3[] lane) => kinds.TryGetValue(lane, out int kind) ? ways.Way(kind, lane, driven.GetValueOrDefault(lane)) : 0;
    private readonly Dictionary<Vector3[], int> driven = new();       // which way the map says it goes

    // Which way lanes run, and which side cars come at you on: from the traffic, twice a second.
    private void LearnWays(List<Vector3[]> lanes, Self me, double now)
    {
        var right = new Vector3(-me.Forward.Z, 0, me.Forward.X);
        if (MathF.Abs(me.TurnRate) < 0.1f)
            foreach (var b in bodies)
            {
                Vector3 d = b.Position - me.Front;
                if (MathF.Abs(d.Y) > 4f) continue;
                float ahead = Vector3.Dot(d, me.Forward), across = Vector3.Dot(d, right), along = Vector3.Dot(b.Velocity, me.Forward);
                beside.Note(now, ahead, across, along);
                if (me.Speed > 5f) wrongWay.Note(now, b.Id, ahead, across, along, Vector3.Dot(b.Velocity, right));
            }
        (Rig.OncomingLeft, Rig.OncomingRight) = (beside.Is(-1, now), beside.Is(1, now));
        if (now - votedAt < 0.5) return;
        votedAt = now;
        foreach (var b in bodies)
        {
            if (new Vector2(b.Velocity.X, b.Velocity.Z).Length() < 4f || Vector3.Distance(b.Position, me.Front) > 150f) continue;
            if (LaneWays.On(lanes, b.Position, b.Velocity) is { } on && kinds.TryGetValue(on.Lane, out int kind)) ways.Vote(kind, b.Id, on.Lane, on.Along);
        }
        string known = $"{ways.Way(1)},{ways.Way(2)},{ways.Way(3)}";
        if (known == waysTold) return;
        waysTold = known;
        Rig.Report($"Cross traffic: which way lanes run, from the traffic: {ways}");
    }

    // Your own indicator: take that road. Returns the line to follow while it does.
    private double openAt = -100;
    private List<Vector3[]> OpenLanes(List<Vector3[]> all, Vector3 you, List<Vector3>? gps, double now)
    {
        var walls = Autonomy.Walls.Now;
        if (hiddenNear.Count == 0 && walls.Count == 0) { closedNow = hiddenNear; return all; }
        if (!ReferenceEquals(openOf, all) || now - openAt > 1)
        {
            openAt = now;
            var closed = ClosedRoads.Closed(walls.Count == 0 ? hiddenNear : hiddenNear.Union(all.Where(walls.Closes)), you, gps);
            // The same list as long as nothing changed: the lane search keeps an index of it.
            if (!ReferenceEquals(openOf, all) || !closed.SequenceEqual(closedNow)) openLanes = closed.Count == 0 ? all
                : all.Except(closed).Except(ClosedRoads.Into(all, closed, l => kinds.GetValueOrDefault(l) == LaneWays.Junction)).ToList();
            (openOf, closedNow) = (all, closed);
        }
        return openLanes;
    }

    private readonly ShoulderDrive shoulder = new();
    private readonly Evade evade = new();
    private readonly ControlChannelDefinition evadeChannel = new() { Id = "CrossTraffic.Swerve", Timeout = 0.15f };
    private readonly ControlChannelDefinition shoulderBlinker = new() { Id = "CrossTraffic.EmergencyLane", Timeout = 0.5f };
    private float shoulderSide, evadeBrake, junctionWas = 999f;
    private bool shoulderSteers, shoulderSignalled;
    private int? signalWant;
    private double signalAt = -100, steeredForYouAt = -100;
    private bool evadeSteered;
    private Vector3? ownSide;                     // your own lane beside you, while you are in the oncoming one
    private double wrongLaneAt = -100, homeAt = -100, flippedAt = -100;

    // Let go of the wheel for good: the game keeps the last steering it was sent.
    private void LeaveShoulder()
    {
        if (evadeSteered) SendSteer(evadeChannel, 0f, 100f);
        evadeSteered = shoulderSteers = false;
        evade.Reset();
        shoulder.Reset();
        Rig.ShoulderLine = "";
    }

    // The emergency lane: stopping there with the route lost, passing a queue, and swerving onto it.
    private LanePath? OnShoulder(List<Line> lines, GameTelemetryData data, Self me, Unit truck, float rigLength, List<Vector3[]> lanes, LanePath? lane, List<Vector3>? gps, double now)
    {
        bool active = shoulder.Active || evade.Active;
        bool laneMode = (int)ApplicationState.Current.DrivingMode >= 1;
        var right = new Vector3(-me.Forward.Z, 0, me.Forward.X);
        // On it, or on the way, the lane is beside you: look it up from there.
        bool wrong = !active && ownSide != null && FsdAwareness.Switches.WrongSide && Rig.Blinker(data) >= 0;
        LanePath? own = active ? LanePath.Follow(lanes, me.Front - right * shoulderSide, me.Forward, 260f, gps: gps, way: WayOf)
                      : wrong ? LanePath.Follow(lanes, ownSide!.Value, me.Forward, 260f, gps: gps, way: WayOf) : lane;
        wrong &= own is { Against: false };
        var road = own == null ? default : Shoulder.Ahead(own, stripsNear, 250f);
        // Lost: something steered until a moment ago and you have not since. Driving by hand without a route is not lost.
        if (routeNow || laneKeep.Now != LaneKeep.State.Off || shoulder.Active) steeredForYouAt = now;
        bool lost = now - steeredForYouAt is > 1.5 and < 30 && youSteeredAt < steeredForYouAt && now - youSteeredAt > 3 && Allowed && laneMode && data.truckInt.gear >= 0
                    && me.Speed > -0.3f && !data.truckBool.parkingBrake && !NearDestination && tollGuide.Now == TollGuide.State.Off;
        if (!active && lost && road.Length < 40f && LanePath.Follow(lanes, me.Front + right * 4.5f, me.Forward, 260f, gps: gps, way: WayOf) is { Against: false } outer
            && Shoulder.Ahead(outer, stripsNear, 250f) is { Length: > 40f } there) (own, road) = (outer, there);   // from the second lane, across the outer one

        var sight = own == null ? new LaneSight(99f, 0f, 0f, 0f) : LaneSight.Of(own, me.Front, me.Forward, me.Speed);
        if (own != null) shoulderSide = sight.Offset;
        float nose = truck.Front - truck.Axle, heading = sight.Heading - nose * sight.Bend;
        var cars = new List<NearCar>();
        if (own != null)
            foreach (var b in bodies)
            {
                Vector3 d = b.Position - me.Front;
                float ahead = Vector3.Dot(d, me.Forward);
                if (MathF.Abs(d.Y) > 6f || ahead is < -100f or > 200f) continue;
                var spot = ahead > 5f ? own.Locate(b.Position) : null;
                cars.Add(new NearCar(spot?.Along ?? ahead, spot?.Side ?? Vector3.Dot(d, right) + sight.Offset, Vector3.Dot(b.Velocity, me.Forward), b.Length));
            }
        bool kick = Rig.YourThrottle(data) > 0.9f, free = tollGuide.Now == TollGuide.State.Off && !Rig.PassingOpposite && wrongSide.Now == WrongSide.Phase.Idle;
        bool auto = Allowed && laneMode;

        var e = evade.Step(new EvadeView(now, FsdAwareness.Switches.Evade && free && !wrong && own != null && MathF.Abs(sight.Offset) < 8f, auto, steerHeld > (auto ? 0.5f : 0.15f) || kick,
            me.Speed, wheelGain.Value, data.truckFloat.gameSteer, sight.Offset, heading, sight.Bend, nose, rigLength, road.Length, road.Across, road.Width, cars));
        if (e.Note != null)
        {
            Rig.Report($"Cross traffic: {e.Note}");
            AudioHandler.Current.Play(DefaultAudio.Warning);
            RecordNow("swerve");
        }
        if (e.Panel != null) lines.Insert(0, new Line(e.Panel, Red));
        evadeBrake = e.Brake;
        if (e.Active) SendSteer(evadeChannel, e.Steer, 100f);

        var o = shoulder.Step(new ShoulderView(now, auto && free && desire.Now != TurnDesire.State.Going && push.Now == QueuePush.State.Idle && !evade.Active,
            steerHeld > 0.5f || kick, me.Speed, own == null || MathF.Abs(sight.Offset) > 50f ? 99f : sight.Offset, heading, rigLength, road.Length, road.Across, road.Width, cars, lost,
            path is { HasError: false, PlannedPath.Count: > 0 }, FsdAwareness.Switches.PullOver, FsdAwareness.Switches.JamLane && !LightsAhead(me.Front, me.Forward, 150f).Lit, junctionWas, e.Done, wrong, Rig.Blinker(data) > 0));
        if (o.Home) homeAt = now;      // the blue line still runs on the other side for a while
        shoulderSteers = o.Steers && own != null;
        if (evadeSteered && !e.Active && !shoulderSteers) SendSteer(evadeChannel, 0f, 100f);   // the game keeps the last steering it was sent
        evadeSteered = e.Active;
        if (o.Pedal is > 0f and var hold) { brake = MathF.Max(brake, hold); why = "emergency lane"; }
        else if (o.Pedal is < 0f and var go) (creep, creepWhy) = (MathF.Max(creep, -go), "emergency lane");
        if (o.Panel != null) lines.Insert(0, new Line(o.Panel, o.Panel.StartsWith("STEER") ? Red : Amber));
        if (o.Note != null)
        {
            Rig.Report($"Cross traffic: {o.Note}");
            if (o.Panel?.StartsWith("STEER") == true || o.Note.Contains("pulling over") || o.Note.Contains("oncoming side")) AudioHandler.Current.Play(DefaultAudio.Warning);
        }
        if (o.Signal != null) signalWant = o.Signal;
        if (signalWant is { } want)
        {
            int have = Rig.Blinker(data);
            if (have == want || (want == 0 && !shoulderSignalled)) { if (want == 0) shoulderSignalled = false; signalWant = null; }
            else if (now - signalAt > 1.5)
            {
                Indicator.Press(shoulderBlinker, want == 0 ? have : want);
                (signalAt, shoulderSignalled) = (now, true);
            }
        }
        Rig.ShoulderLine = "Emergency lane: " + shoulder.Status;
        return shoulderSteers ? own!.Shifted(shoulder.OffsetAt) : null;
    }

    private LanePath? Desire(List<Line> lines, GameTelemetryData data, Self me, List<Vector3[]> lanes, int blink, double now)
    {
        double pressed = OutputWatch.SinceStalk;
        bool its = PathfindingLink.Its();
        var (given, cancelled) = signals.Step(blink, pressed, its);
        // Written down each time, so a signal taken for the wrong one's can be traced.
        if (blink != 0 && blink != blinkTold)
            Rig.Report($"Cross traffic: signal {(blink < 0 ? "left" : "right")}: " + (given != 0 ? "yours" : its ? "Pathfinding's" : $"pressed by ETS2LA or a plugin {pressed:F1} s ago"));
        blinkTold = blink;
        bool laneMode = (int)ApplicationState.Current.DrivingMode >= 1;
        bool on = FsdAwareness.Switches.TurnDesire && Allowed && laneMode && learner.GainAt(me.Speed) != null && !Rig.PassingOpposite
                  && tollGuide.Now == TollGuide.State.Off && push.Now == QueuePush.State.Idle && wrongSide.Now == WrongSide.Phase.Idle && me.Speed > -0.5f && !shoulder.Active && !evade.Active;
        int side = given != 0 ? given : desire.Side;
        bool free = !(side < 0 ? Rig.OncomingLeft : Rig.OncomingRight) && !Rig.Occupied(Rig.Read(data), me.Speed, side);
        var r = desire.Step(new DesireView(now, on, steerHeld > 0.5f, given, cancelled, me.Speed, me.Front, me.Forward, free,
            (s, within, over) => LanePath.Turning(lanes, me.Front, me.Forward, 220f, s, within, over, WayOf),
            blink == side || (blink == -side && given == 0), routeChanging || now - wrongLaneAt < 0.5, p => routeNow && TurnDesire.Shared(p, routePoints, GpsAhead(me.Front))));
        if (r.SignalOff && blink == desire.Side) Indicator.Press(desireChannel, blink);
        // Pathfinding flipped your signal over (21 Dec 23:48:40): put it back, once, so that what you see is what it does.
        else if (desire.Now == TurnDesire.State.Going && blink == -desire.Side && given == 0 && desire.Exit > 5f && now - flippedAt > 8)
        {
            flippedAt = now;
            Indicator.Press(desireChannel, desire.Side);
        }
        if (r.Limit < 900f && BendSpeed.Brake(me.Speed, r.Limit) is > 0f and var slow)
        {
            brake = MathF.Max(brake, slow);
            why = $"slowing to {r.Limit * 3.6f:F0} km/h for the turn you asked for";
        }
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, r.Panel.StartsWith("STEER") ? Red : Green));
        if (r.Note != null)
        {
            Rig.Report($"Cross traffic: {r.Note}");
            if (r.Panel?.StartsWith("STEER") == true) AudioHandler.Current.Play(DefaultAudio.Warning);
        }
        Rig.DesireLine = "Turn desire: " + (FsdAwareness.Switches.TurnDesire ? desire.Status : "switched off");
        return r.Path;
    }

    // Whether the blue line is one to leave for the green one just now.
    private bool Distrust(PlannedPathData planned, List<RoutePoint>? sampled, Unit truck, float speed, double now)
    {
        bool bad = false;
        try
        {
            if (FsdAwareness.Switches.GreenFirst && Allowed && sampled is { Count: > 3 } && !Rig.PassingOpposite && tollGuide.Now == TollGuide.State.Off)
            {
                var f = Ahead2(truck);
                var front = truck.Origin + new Vector3(f.X, 0, f.Y) * truck.Front;
                var ahead = sampled.Where(p => p.Distance >= truck.Front).Select(p => new Vector2(p.Position.X, p.Position.Z)).ToList();
                // A lane change under way or planned moves over on its own: the bare line jumps there, the steering does not.
                bool changing = planned.PlannedPath.Take(2).Any(i => i.targetLaneIndex != 0);
                float? jump = changing ? null : BendSpeed.Jump(ahead, speed * 1.5f);
                float off = LanePath.ToLine(sampled.Select(p => p.Position).ToList(), front);
                bool moved = now - desire.DoneAt < 12 || now - pushedAt < 12 || now - homeAt < 25;
                wallAhead = null;
                closedAhead = speed > ClosedRoads.Fastest ? null : ClosedRoads.Ahead(sampled.Select(p => (p.Position, p.Distance - truck.Front)).ToList(), closedNow, MathF.Max(45f, speed * 4f));
                // A wall the game has put across it, straight from the map files: that is no guess, at any speed.
                var way = sampled.Where(p => p.Distance >= truck.Front).Select(p => p.Position).ToList();
                // Seen for half a second, though: the route can point anywhere for a moment.
                float? wall = Autonomy.Walls.Now.Across(way, MathF.Max(60f, speed * 7f));
                if (wall == null) wallSince = -1; else if (wallSince < 0) wallSince = now;
                if (wall is { } w && now - wallSince > 0.5 && w < (closedAhead ?? float.MaxValue)) closedAhead = wallAhead = w;
                bad = trust.Bad(now, speed, jump, off, moved && !changing, MathF.Abs(LaneSight.Of(seen.Lane, front, new Vector3(f.X, 0, f.Y), speed).Offset) < 1.5f,
                                closedAhead is { } shut && seen.Lane != null && LaneSight.Length(seen.Lane) > shut + 12f ? shut : null);
            }
        }
        catch { } // the path can change under us
        if (bad != distrusted)
        {
            distrusted = bad;
            Rig.Report(bad ? $"Cross traffic: green line first: {trust.Why}" : "Cross traffic: green line first: over, blue line again");
        }
        return bad;
    }

    // Oncoming cars pass on your kerb side: you are on the other direction's road. Slow, and call you.
    private void AgainstTraffic(List<Line> lines, GameTelemetryData data, float speed)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (!wrongWay.Step(now) || !FsdAwareness.Switches.WrongSide || Rig.PassingOpposite) return;
        lines.Insert(0, new Line("WRONG WAY: oncoming traffic passes on your kerb side. Take over", Red));
        if (now - wrongWayAt > 6)
        {
            wrongWayAt = now;
            Rig.Report($"Cross traffic: driving against the traffic at {speed * 3.6f:F0} km/h: slowing down, take over");
            AudioHandler.Current.Play(DefaultAudio.Warning);
        }
        if (!Allowed || speed < WrongWay.Slow || Rig.YourThrottle(data) > 0.9f) return;
        brake = MathF.Max(brake, Math.Clamp(0.08f + (speed - WrongWay.Slow) * 0.02f, 0.08f, 0.3f));
        why = "driving against the traffic";
    }

    // An exit or a bend too tight for the speed: slow down for it in time (20 Dec 14:00:10, an exit taken at 170 km/h).
    // What the autonomy part wants from the pedals: its speed for a tight spot, a green light, the way into a yard.
    private void Obey(List<Line> lines, GameTelemetryData data, float speed, float front)
    {
        if (!Allowed || Rig.YourThrottle(data) > 0.9f || speed < -0.3f) return;
        if (ExitCoach.Ease > brake) (brake, why) = (ExitCoach.Ease, "a little slower, for a gap into the lane your exit needs");
        var wish = Wish.Now;
        if (!wish.Fresh(Wheel.Time)) return;
        float pedal = Wish.Pedal(speed, wish.Cap, wish.Hold, wish.StopIn, wish.End);
        if (pedal > brake) { brake = pedal; why = wish.Why; }
        else if (pedal < 0f && brake <= 0f && !SomethingJustAhead(data, front)) (creep, creepWhy) = (MathF.Max(creep, -pedal), wish.Why);
    }

    private void SlowForBends(List<Line> lines, GameTelemetryData data, Unit truck, PlannedPathData? planned, float speed)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (!FsdAwareness.Switches.BendSpeed || speed < 50f / 3.6f || desire.Now == TurnDesire.State.Going) { bendLimit = bendBefore = 999f; return; }
        if (now - bendAt >= 0.3)
        {
            bendAt = now;
            var ahead = new List<Vector2>();
            if (planned is { HasError: false, PlannedPath.Count: > 0 } && !distrusted)
            {
                float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength;
                for (float s = truck.Front; s <= 400f && here + s < planned.TotalLength; s += 5f)
                    try
                    {
                        if (planned.InterpolateDist(here + s, affectLaneChange: false) is { } p) ahead.Add(new Vector2(p.Position.X, p.Position.Z));
                    }
                    catch { break; }
            }
            else if (laneKeep.Now == LaneKeep.State.On && seen.Lane is { } green)
                ahead = green.Points.Select(p => new Vector2(p.X, p.Z)).ToList();
            float fresh = BendSpeed.Limit(ahead, 4.5f, 2.5f);
            // Seen twice running, so one odd reading of the route does nothing.
            bendLimit = MathF.Max(fresh, bendBefore);
            bendBefore = fresh;
        }
        float slow = BendSpeed.Brake(speed, bendLimit);
        if (slow <= 0f) return;
        lines.Insert(0, new Line($"TOO FAST for the bend ahead: {bendLimit * 3.6f:F0} km/h", Amber));
        if (now - bendWarnedAt > 15)
        {
            bendWarnedAt = now;
            Rig.Report($"Cross traffic: {speed * 3.6f:F0} km/h is too fast for the bend ahead, {bendLimit * 3.6f:F0} would do");
            if (speed > bendLimit + 5f) AudioHandler.Current.Play(DefaultAudio.SoftWarning);
        }
        if (!Allowed || Rig.YourThrottle(data) > 0.9f) return;
        brake = MathF.Max(brake, slow);
        why = $"slowing to {bendLimit * 3.6f:F0} km/h for a bend ahead";
    }

    private void KeepLane(List<Line> lines, GameTelemetryData data, List<Unit> rig, PlannedPathData? planned, List<RoutePoint>? sampled, float speed)
    {
        Unit truck = rig[0];
        double now = clock.Elapsed.TotalSeconds;
        bool route = planned is { HasError: false, PlannedPath.Count: > 0 };
        bool nobody = Nobody(data, truck, sampled, speed, now);
        if (nobody) route = false;                                  // it is there, but nobody follows it
        if (route) routeSeenAt = now;
        bool going = desire.Now == TurnDesire.State.Going || shoulderSteers;
        closedAhead = wallAhead = null;
        if (route && (going || Distrust(planned!, sampled, truck, speed, now))) route = false;
        if (closedAhead is { } shut && !distrusted)
        {
            lines.Insert(0, new Line($"CLOSED ROAD in {shut:F0} m on the route: steer yourself", Red));
            if (now - closedToldAt > 20)
            {
                closedToldAt = now;
                Rig.Report($"Cross traffic: the route goes into a closed road in {shut:F0} m and there is no other green line: slowing down, steer yourself");
                AudioHandler.Current.Play(DefaultAudio.Warning);
            }
            if (Allowed && Rig.YourThrottle(data) < 0.9f && BendSpeed.Brake(speed, 15f / 3.6f) is > 0f and var ease) { brake = MathF.Max(brake, ease); why = "closed road ahead"; }
            // In front of a wall it stands, whatever anybody else thinks of the way. From road speed it eases off first, as above.
            if (wallAhead is { } solid && speed < 52f / 3.6f && Allowed && Rig.YourThrottle(data) < 0.9f && solid < 4f + speed * speed / 4f + speed * 0.5f)
                (brake, why) = (MathF.Max(brake, speed < 0.5f ? 0.2f : Math.Clamp(speed * speed / (2f * MathF.Max(solid - 2.5f, 0.8f)) / 6f, 0.15f, 1f)), "wall across the road");
        }
        routeNow = route;
        routePoints = sampled?.Select(p => p.Position).ToList();
        try { routeChanging = planned != null && planned.PlannedPath.Take(1).Any(i => i.targetLaneIndex != 0); }
        catch { } // the path can change under us
        float curvature = turning.Rate / MathF.Max(speed, 1f);
        if (route) learner.Seen(now, curvature, speed);
        wheelGain.Seen(now, speed, data.truckFloat.gameSteer, curvature);

        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var front = truck.Origin + forward * truck.Front;
        aloneLine = nobody && seen.Lane == null ? AloneLine(front, forward, sampled, speed) : null;
        var lane = seen.Lane ?? aloneLine;
        var (offset, heading, bend, left) = Rig.Sight = LaneSight.Of(lane, front, forward, speed);
        Rig.LaneAssistAsks = Asked(now) ?? 0f;
        // Read at the bumper, the line always points further into a bend than the truck should: the truck turns about its rear axle,
        // and the nose swings out ahead of it. Uncorrected it ran 1.4 m inside a 120 m bend for 6 s, along the barrier (21 Dec 23:58:05).
        heading -= (truck.Front - truck.Axle) * bend;
        bool laneMode = (int)ApplicationState.Current.DrivingMode >= 1; // as lane assist checks it
        // Your indicator with the route gone (in the wrong lane, turning): the green line moves over
        // into that lane, and lane keep may take you there, however long the route has been gone.
        int blinkNow = Rig.Blinker(data);
        if (blinkNow != 0 && blinkNow != keepBlink && !route && !going) { laneKeep.Rearm(); keepBlinkAt = now; }
        keepBlink = blinkNow;
        double sinceRoute = blinkNow != 0 && now - keepBlinkAt < 10 ? Math.Min(now - routeSeenAt, now - keepBlinkAt) : now - routeSeenAt;
        if (lane != null) swing.Passed(lane, front);
        // Below 40 km/h the whole rig is planned along the line, trailer included.
        SwingPlan? plan = !route && lane != null && Allowed && laneMode && data.truckInt.gear >= 0 && speed > -0.3f && speed < Swing.Fastest + (swinging ? 1f : 0f)
            ? PlanRig(lane, rig, front, forward, speed, data.truckFloat.gameSteer) : null;
        swinging = plan != null;
        if (steerHeld > 0.4f) youSteeredAt = now;
        if (plan == null) swing.Reset();
        if (evade.Active) { wasGoing = false; return; }       // that one has the wheel
        if (going && !wasGoing) laneKeep.Rearm();
        wasGoing = going;
        var r = laneKeep.Step(new KeepView(now, Allowed && !Outranked(Hand.QueuePush) && tollGuide.Now == TollGuide.State.Off && wrongSide.Now == WrongSide.Phase.Idle, laneMode, route, sinceRoute, speed, offset, heading,
                                           bend, left, curvature, plan != null || nobody ? wheelGain.Value : GainAt(speed), data.truckFloat.gameSteer, plan?.Curvature, gpsLine.Line != null && !NearDestination && !data.truckBool.parkingBrake && now - youSteeredAt > 3, nobody, going));
        if (nobody && laneKeep.Now == LaneKeep.State.On) r = MindAlone(data, r, offset, speed, now);
        if (plan is { } swung && laneKeep.Now == LaneKeep.State.On) MindTrailer(lines, data, swung, speed);
        if (going && r.Panel?.StartsWith("LANE KEEP") == true) r = r with { Panel = null };   // its own line says more
        else if (distrusted && r.Panel?.StartsWith("LANE KEEP") == true) r = r with { Panel = "GREEN LINE: " + trust.Why };
        if (r.Steer is float steer) SendSteer(steerChannel, steer, r.Weight); // the green line decides, not what is left of lane assist
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, r.Panel.StartsWith("STEER") ? Red : Amber));
        if (r.Note != null)
        {
            Rig.Report($"Cross traffic: {r.Note}");
            if (r.Panel?.StartsWith("STEER") == true) AudioHandler.Current.Play(DefaultAudio.Warning);
        }
    }

    private readonly Alone alone = new();
    private double askedLast = -100;        // lane assist's last word that was not 0
    private LanePath? aloneLine;            // the way back to the road while nobody steers and you are not in a lane

    private bool Nobody(GameTelemetryData data, Unit truck, List<RoutePoint>? sampled, float speed, double now)
    {
        var f = Ahead2(truck);
        var front = truck.Origin + new Vector3(f.X, 0, f.Y) * truck.Front;
        float blue = sampled is { Count: > 1 } ? LanePath.ToLine(sampled.Select(p => p.Position).ToList(), front) : 99f;
        bool other = evade.Active || shoulder.Active || desire.Now == TurnDesire.State.Going || push.Now != QueuePush.State.Idle || tollGuide.Now != TollGuide.State.Off
                     || wrongSide.Now != WrongSide.Phase.Idle || Wheel.Shared.Now(Wheel.Time) is Hand.Arrival or Hand.TightFit;
        string? note = alone.Step(new Alone.View(now, FsdAwareness.Switches.SteerGuard && Allowed && (int)ApplicationState.Current.DrivingMode >= 1 && data.truckInt.gear >= 0, speed,
            Asked(now), !alone.Now && laneKeep.Now == LaneKeep.State.On, steerHeld > 0.3f || (alone.Now && Rig.YourThrottle(data) > 0.9f && speed < 8f), other, blue, SteerGuard.Cap(speed, wheelGain.Value, SteerGuard.CalmLateral), askedLast));
        if (note != null) Rig.Report($"Cross traffic: {note}");
        return alone.Now;
    }

    // Beside the road or between two lanes: the nearest lane that can be reached, else the blue line itself.
    private LanePath? AloneLine(Vector3 front, Vector3 forward, List<RoutePoint>? sampled, float speed)
    {
        // The one already on the way to, as long as it leads on.
        if (aloneLine != null && LaneSight.Of(aloneLine, front, forward, speed) is { Offset: < LaneKeep.FarAlone and > -LaneKeep.FarAlone, Left: > 60f }) return aloneLine;
        var scene = Autonomy.Scenery.Latest;
        // A rail between here and there: another road. Looked at a little ahead as well, where the truck would cross.
        bool Free(Vector3 at)
        {
            if (scene == null) return true;
            Vector2 a = new(front.X, front.Z), to = new Vector2(at.X, at.Z) - a, f = new(forward.X, forward.Z);
            float far = to.Length();
            if (far < 1.5f) return true;
            for (float ahead = 0f; ahead <= 40f; ahead += 10f)
                if (scene.Field.Ray(a + f * ahead + to / far * 1.3f, to / far, front.Y + 0.6f, far - 1.3f) != null) return false;
            return true;
        }
        return LanePath.Nearest(lanesOpen, front, forward, 220f, 6.5f, gpsLine.Line, WayOf, Free)
               ?? (sampled != null && LanePath.ToLine(sampled.Select(p => p.Position).ToList(), front) < 6f ? LanePath.Along(sampled.Select(p => p.Position)) : null);
    }

    // Back to the lane at a speed at which that is easy, and no faster than 80 while ETS2LA has not taken over again.
    private KeepOut MindAlone(GameTelemetryData data, KeepOut r, float offset, float speed, double now)
    {
        float most = MathF.Abs(offset) > 1.2f ? 70f / 3.6f : now - alone.Since > 4 ? 80f / 3.6f : 999f;
        if (speed > most && Rig.YourThrottle(data) < 0.9f && brake < 0.1f) (brake, creep, why) = (0.1f, 0f, "nobody else is steering");
        if (r.Panel?.StartsWith("LANE KEEP") != true) return r;
        return r with { Panel = MathF.Abs(offset) > 1.2f ? $"ETS2LA STOPPED STEERING: back to the lane, {MathF.Abs(offset):F1} m to the {(offset > 0f ? "left" : "right")}" : "ETS2LA STOPPED STEERING: following the map lane" };
    }

    private readonly QueuePush push = new();
    private readonly LaneMemory pushLanes = new();
    private readonly ControlChannelDefinition pushChannel = new() { Id = "CrossTraffic.QueuePush", Timeout = 0.15f };
    private double pushPressSince = -1;

    // A dead lane with the left lane still moving: stop short of the queue, then push the cab across.
    private void PushQueue(List<Line> lines, GameTelemetryData data, Unit truck, float speed, float rigLength)
    {
        double now = clock.Elapsed.TotalSeconds;
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);
        Vector3 bumper = truck.Origin + forward * truck.Front;

        var cars = new List<PushCar>();
        foreach (var b in bodies)
        {
            Vector3 d = b.Position - bumper;
            float ahead = Vector3.Dot(d, forward), side = Vector3.Dot(d, right);
            if (ahead < -60f || ahead > 80f || MathF.Abs(side) > 12f || MathF.Abs(d.Y) > 6f) continue;
            cars.Add(new PushCar(ahead, side, Vector3.Dot(b.Velocity, forward), b.Length));
        }

        float offset = 99f, heading = 0f, bend = 0f;
        // Over the line the map no longer calls it your lane: measure against the one we started in.
        var lane = pushLanes.Pick(seen.Lane, push.Now != QueuePush.State.Idle, now, bumper);
        if (lane != null && lane.Locate(bumper) is { } here)
        {
            offset = here.Side;
            var f2 = new Vector2(forward.X, forward.Z);
            heading = MathF.Atan2(f2.X * here.Direction.Y - f2.Y * here.Direction.X, Vector2.Dot(f2, here.Direction));
            var (_, d1) = lane.At(here.Along);
            var (_, d2) = lane.At(here.Along + 30f);
            bend = MathF.Atan2(d1.X * d2.Y - d1.Y * d2.X, Vector2.Dot(d1, d2)) / 30f;
        }

        // 15 Dec: "you are driving" showed with FSD on and nobody touching anything: ETS2LA's own throttle read as
        // yours (its channels add up in the game's figure), and spurious steering input. Firmer test, and say which.
        float pedal = Rig.YourThrottle(data);
        bool pressing = pedal > 0.6f;
        if (!pressing) pushPressSince = -1; else if (pushPressSince < 0) pushPressSince = now;
        bool pedalHeld = pressing && now - pushPressSince >= 0.5;
        bool youAct = steerHeld > 0.5f || pedalHeld;
        string youWhy = steerHeld > 0.5f ? $"steering input {data.truckFloat.userSteer:+0.0;-0.0} held for {steerHeld:F1} s"
                      : pedalHeld ? $"pedal {pedal:F1}, truck's own {data.truckFloat.gameThrottle:F1}" : "";

        var r = push.Step(new PushView(now, Allowed, FsdAwareness.Switches.QueuePush && !Outranked(Hand.QueuePush) && tollGuide.Now == TollGuide.State.Off && desire.Now != TurnDesire.State.Going && !shoulder.Active && !evade.Active, speed,
                                       GainAt(speed), youAct, rigLength, offset, heading, bend, cars, junctionAhead,
                                       LightsAhead(bumper, forward, 100f).Lit));
        if (r.Steer is float s)
        {
            SendSteer(pushChannel, s, 100f); // above lane assist (weight 1)
        }
        if (r.Owns)
        {
            if (r.Pedal > 0f) { brake = MathF.Max(brake, r.Pedal); why = "queue push"; }
            else if (r.Pedal < 0f && brake <= 0f) (creep, creepWhy) = (MathF.Max(creep, -r.Pedal), "queue push");
        }
        if (push.Now != QueuePush.State.Idle) pushedAt = now;
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, Amber));
        if (r.Note != null) Rig.Report($"Cross traffic: {r.Note}");
        Rig.PushLine = "Queue push: " + push.Status + (youAct && youWhy.Length > 0 ? $" ({youWhy})" : "");
    }

    private readonly SteerGuard steerGuard = new();
    private readonly ControlChannelDefinition guardChannel = new() { Id = "CrossTraffic.SteerGuard", Timeout = 0.15f };

    // 13 Dec 12:21: steering to full lock at 101 km/h after a route change. Hold the wheel and slow down.
    private void GuardSteering(List<Line> lines, GameTelemetryData data, Unit truck, float speed)
    {
        double now = clock.Elapsed.TotalSeconds;
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        Vector3 front = truck.Origin + forward * truck.Front;
        var (offset, heading, bend, _) = LaneSight.Of(seen.Lane ?? aloneLine, front, forward, speed);
        bool steering = Allowed && (int)ApplicationState.Current.DrivingMode >= 1; // the assists steer
        bool busy = Outranked(Hand.SteerGuard) || desire.Now == TurnDesire.State.Going || wrongSide.Now != WrongSide.Phase.Idle || laneKeep.Now != LaneKeep.State.Off || push.Now != QueuePush.State.Idle || tollGuide.Now != TollGuide.State.Off;
        // Held, not a blip: the steering input read exactly +-1 in short bursts (1164 FSD frames since 12 Dec) with nobody steering.
        bool youAct = steerHeld > 0.3f;
        var r = steerGuard.Step(new GuardView(now, FsdAwareness.Switches.SteerGuard, steering, busy, youAct, speed,
                                              data.truckFloat.gameSteer, GainAt(speed), offset, heading, bend, Asked(now), alone.Now));
        if (r.Steer == null && r.Note != null) Wheel.Shared.Leave(Hand.SteerGuard, Wheel.Time);   // whoever is next need not wait
        if (r.Steer is float s) SendSteer(guardChannel, s, 100f); // above lane assist (weight 1)
        if (r.Pedal > brake)
        {
            brake = r.Pedal;
            creep = 0f;
            why = "steering limiter";
        }
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, Red));
        if (r.Note != null)
        {
            Rig.Report($"Cross traffic: {r.Note}");
            if (r.Pedal > 0f) AudioHandler.Current.Play(DefaultAudio.Warning); // not for a jerk caught in passing
        }
        Rig.GuardLine = "Steering limiter: " + steerGuard.Status
                        + (youAct && steerGuard.Now == SteerGuard.State.Idle ? $" (steering input {data.truckFloat.userSteer:+0.0;-0.0} held for {steerHeld:F1} s)" : "");
    }

    private float steerHeld;
    private double steerSeenAt, guideToldAt;
    private int tollTries, tollAtEnd; // Enter presses at this barrier, and at the closest spot
    private bool tollAsked;
    private float tollStopAt = 5f;
    private readonly LimitGuard limitGuard = new();
    private double tollPressSince = -1;
    /// <summary>Your throttle on the barrier stop only counts once it has been held for 0.3 s. Single readings of 1.0 turned up
    /// 107 times in 198 presses on 12 Dec (the game's throttle and ETS2LA's own going out of step for one frame), and each one
    /// switched the barrier stop off.</summary>
    private bool TollThrottleHeld(bool pressing)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (!pressing) { tollPressSince = -1; return false; }
        if (tollPressSince < 0) tollPressSince = now;
        return now - tollPressSince >= 0.3;
    }
    private static readonly System.Reflection.FieldInfo? lastLimitField =
        typeof(ApplicationState).GetField("lastSpeedLimit", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);

    // Keeps ETS2LA from dropping you to your offset (20 km/h) where the game has no speed limit.
    private void GuardLimit(GameTelemetryData data)
    {
        var state = ApplicationState.Current;
        if (lastLimitField?.GetValue(state) is not float last) return;
        if (limitGuard.Step(clock.Elapsed.TotalSeconds, data.truckFloat.speedLimit, state.DesiredSpeed, last) is not { } put) return;
        float was = state.DesiredSpeed;
        state.DesiredSpeed = put.Desired;
        lastLimitField.SetValue(state, put.Last);
        Rig.Report($"Cross traffic: no speed limit here; ETS2LA set {was * 3.6f:F0} km/h, kept {put.Desired * 3.6f:F0} km/h");
    }

    private readonly Recovery recovery = new();
    private readonly ControlChannelDefinition reverseKey = new() { Id = "CrossTraffic.Reverse", Timeout = 0.5f };
    private readonly ControlChannelDefinition driveKey = new() { Id = "CrossTraffic.Drive", Timeout = 0.5f };
    private double lastHitAt = -100;

    // After a crash: hold a truck that spun round, or back off a vehicle you nosed into.
    private readonly WrongSide wrongSide = new();
    private readonly ControlChannelDefinition wrongChannel = new() { Id = "CrossTraffic.WrongSide", Timeout = 0.15f };
    private LanePath? wrongHome;
    private (Vector2 From, Vector2 Along)? wrongLine;
    private double wrongSignalAt = -10, wrongPressSince = -1;

    // Stopped on the wrong side facing a car: back off if need be, pull right into your lane (see WrongSide).
    private Rescue GetBack(List<Line> lines, GameTelemetryData data, List<Unit> rig, float speed, bool hitNow, Rescue rescue)
    {
        double now = clock.Elapsed.TotalSeconds;
        Unit truck = rig[0];
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);
        Vector3 bumper = truck.Origin + forward * truck.Front;
        var f2 = new Vector2(forward.X, forward.Z);

        var cars = new List<Near>();
        Vector2 facingAlong = default;
        foreach (var b in bodies)
        {
            Vector3 d = b.Position - bumper;
            float ahead = Vector3.Dot(d, forward), side = Vector3.Dot(d, right);
            if (ahead < -60f || ahead > 60f || MathF.Abs(side) > 12f || MathF.Abs(d.Y) > 6f) continue;
            // A vehicle's axis runs from its nose to its tail: one facing you has it pointing your way.
            Vector3 axis = b.Axis == Vector3.Zero ? Vector3.Zero : Vector3.Normalize(b.Axis);
            bool facing = Vector3.Dot(axis, forward) > 0.7f;
            if (facing && ahead is > -3f and < 20f && MathF.Abs(side) < 3f) facingAlong = Vector2.Normalize(new(axis.X, axis.Z));
            cars.Add(new Near(ahead, side, Vector3.Dot(b.Velocity, forward), b.Length, facing));
        }

        // Your own lane is picked while standing and kept: it is not to be found again with the wheel hard over.
        if (wrongSide.Now == WrongSide.Phase.Idle)
        {
            wrongHome = null;
            wrongLine = null;
            if (MathF.Abs(speed) < 0.5f && facingAlong != default)
            {
                List<Vector3[]> lanes = LanesNear(bumper);
                var over = RoadHelp.OverLine(lanes.Where(centres.ContainsKey).Select(l => (l, centres[l])), bumper, forward);
                Vector3? homeAt = over is { Left: >= WrongSide.Over } o ? o.Home
                    // The map may call this lane yours; a stopped car facing you in it says otherwise. Not at lights, junctions or booths.
                    : cars.Any(k => k.Facing && k.Ahead is > -3f and < 12f && MathF.Abs(k.Right) < 2.4f) && junctionAhead > 30f && gateLine == null
                      && !LightsAhead(bumper, forward, 60f).Lit ? LaneWays.NextRight(lanes, bumper, forward, WayOf) : null;
                if (homeAt is { } h)
                {
                    wrongHome = LanePath.Follow(lanes, h, forward, 80f);
                    wrongLine = (new Vector2(h.X, h.Z), facingAlong);
                }
            }
        }

        float? offset = null;
        float heading = 0f;
        Vector2 along = default;
        if (wrongHome != null && wrongHome.Locate(bumper) is { } here) { offset = here.Side; along = here.Direction; }
        else if (wrongLine is { } line)
        {
            along = line.Along;
            offset = WrongSide.OffsetFrom(new Vector2(bumper.X, bumper.Z), line.From, along);
        }
        if (offset != null) heading = WrongSide.HeadingOff(f2, along);

        // Longer holds than elsewhere: the steering input reads a false +-1 in bursts, and this has to work while you sleep.
        // Not the brake reading: it includes the assists' own braking. Your brake stops the truck in the game regardless.
        bool pressing = Rig.YourThrottle(data) > 0.6f;
        if (!pressing) wrongPressSince = -1; else if (wrongPressSince < 0) wrongPressSince = now;
        bool youAct = steerHeld > 1.2f || (pressing && now - wrongPressSince >= 0.5);
        // Lane keep along the oncoming lane is no reason to stay there (22 Dec 00:56:57: it kept this from starting).
        bool busy = desire.Now == TurnDesire.State.Going || (laneKeep.Now != LaneKeep.State.Off && !(offset < -WrongSide.Over)) || shoulder.Active || push.Now != QueuePush.State.Idle || tollGuide.Now != TollGuide.State.Off
                    || (recovery.Now != Recovery.Phase.Idle && wrongSide.Now != WrongSide.Phase.Backing);
        var w = wrongSide.Step(new WrongView(now, FsdAwareness.Switches.WrongSide, Allowed, busy, youAct, speed, data.truckInt.gear,
            GainAt(MathF.Max(speed, 2f)), offset, heading, hitNow, Geometry.RigLength(rig), bumper.X, bumper.Z, cars,
            wrongSide.Now == WrongSide.Phase.Backing && recovery.Now != Recovery.Phase.Idle,
            recovery.Now == Recovery.Phase.Held));
        Rig.WrongLine = "Wrong side: " + wrongSide.Status;
        if (w.BackUp > 0f) recovery.BackUp(now, w.BackUp);
        if (w.Steer is float s) SendSteer(wrongChannel, s, 100f);

        int blinker = Rig.Blinker(data);
        if (w.Signal && blinker <= 0 && now - wrongSignalAt > 1.5) { wrongSignalAt = now; Indicator.Press(wrongChannel, 1); }
        else if (!w.Signal && w.Steer == 0f && w.Note != null && blinker == 1) Indicator.Press(wrongChannel, 1); // ours: cancel it

        if (w.Panel != null) lines.Insert(0, new Line(w.Panel, Red));
        if (w.Note != null)
        {
            Rig.Report($"Cross traffic: {w.Note}");
            if (w.Owns || w.BackUp > 0f) AudioHandler.Current.Play(DefaultAudio.Warning);
        }
        if (!w.Owns) return rescue;
        brake = creep = 0f;
        why = "wrong side";
        return new Rescue(w.Brake, w.Throttle, false, false, true, w.Panel, null);
    }

    private Rescue Recover(List<Line> lines, GameTelemetryData data, List<Unit> rig, PlannedPathData? planned, float speed, bool hitNow)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (hitNow) lastHitAt = now;
        Unit truck = rig[0], last = rig[^1];
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));

        // Facing against your own route, soon after a crash: spun round. Pathfinding then
        // crawls you along at 20 km/h the wrong way.
        float turned = 0f;
        if (now - lastHitAt < 30 && planned is { HasError: false, PlannedPath.Count: > 0 })
        {
            var route = SampleRoute(planned, truck.Origin);
            int i = route.FindIndex(p => p.Distance >= 0);
            if (i >= 0 && i + 1 < route.Count)
            {
                Vector3 way = route[i + 1].Position - route[i].Position;
                way.Y = 0;
                if (way.LengthSquared() > 0.01f)
                    turned = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(way), forward), -1f, 1f)) * 180f / MathF.PI;
            }
        }

        var me = new Self(truck.Origin + forward * truck.Front, forward, speed, 0f);
        bool contact = Aeb.StoppedAhead(me, bodies, null, 1.2f);

        // Free room behind the last unit's own back end, and anything coming up behind.
        float lastAngle = last.Heading * MathF.Tau;
        var lastForward = new Vector3(-MathF.Sin(lastAngle), 0, -MathF.Cos(lastAngle));
        float behind = 99f;
        bool approaching = false;
        foreach (var b in bodies)
        {
            var (along, side) = last.ToLocal(b.Position);
            if (MathF.Abs(side) > 2.4f || along > -last.Rear + 1f) continue;
            float gap = -last.Rear - along - b.Length / 2f;
            behind = MathF.Min(behind, MathF.Max(gap, 0f));
            if (gap < 40f && Vector3.Dot(b.Velocity, lastForward) > 1.5f) approaching = true;
        }
        (freeBehind, comingBehind) = (behind, approaching);
        bool straight = rig.All(u => MathF.Abs(MathF.IEEERemainder(u.Heading - truck.Heading, 1f)) * 360f < 10f);

        var r = recovery.Step(new Stuck(now, Allowed, speed, data.truckInt.gear, Rig.YourThrottle(data) > 0.9f, truck.Origin,
                                        hitNow, contact, Rig.YourThrottle(data) > 0.2f && MathF.Abs(speed) < 0.5f,
                                        turned, straight, behind, approaching));
        if (r.Reverse) Press(reverseKey, new ControlVariables { gearreverse = true });
        if (r.Drive) Press(driveKey, new ControlVariables { geardrive = true });
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, Red));
        if (!r.Owns && r.Brake > 0f)
        {
            brake = MathF.Max(brake, r.Brake);
            why = r.Panel ?? "crash recovery";
        }
        if (r.Note != null)
        {
            Rig.Report($"Cross traffic: {r.Note}");
            if (r.Panel is { } alarm && (alarm.StartsWith("SPUN") || alarm.StartsWith("STOPPED")))
            {
                AudioHandler.Current.Play(DefaultAudio.Warning);
                NotificationHandler.Current.SendNotification(new Notification
                {
                    Id = "CrossTraffic.Recovery",
                    Title = "Crash: take over",
                    Content = alarm,
                    CloseAfter = 10,
                });
            }
        }
        return r;
    }

    private static void Press(ControlChannelDefinition key, ControlVariables what)
    {
        _ = GameOutput.Current;
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = key,
            Properties = new ControlProperties { BooleanType = ControlBooleanType.TrueToToggle },
            Variables = what,
        });
    }

    // The barrier you are driving up to: on your route, or without one straight ahead.
    private double routeAt = -100;
    private bool lostWarned;

    // Pathfinding drops the route when the truck strays from it (a lane change squeezed into a
    // junction, say). Steering then holds its last value while cruise control speeds up with
    // nothing ahead to go by. Warn, and brake gently until the route is back or you are slow.
    private void RouteLost(List<Line> lines, GameTelemetryData data)
    {
        double now = clock.Elapsed.TotalSeconds;
        float speed = Rig.Speed(data);
        if (!Allowed || routeAt < 0 || now - routeAt < 0.5 || now - routeAt > 8) return;
        lines.Add(new Line("ROUTE LOST: steer yourself", Red));
        // Only when the wheel was left turned: that runs you off the road. Going straight, a route
        // that drops for a few seconds (map mods Pathfinding cannot read do this all the time)
        // needs no brake: it used to stop you dead on the motorway.
        bool turned = MathF.Abs(data.truckFloat.gameSteer) > 0.1f && laneKeep.Now == LaneKeep.State.Off;
        if (turned && now - routeAt < 4.5 && speed > 10f / 3.6f)
        {
            brake = MathF.Max(brake, 0.3f);
            why = "route lost with the wheel turned";
        }
        if (lostWarned) return;
        lostWarned = true;
        if (!turned)
        {
            Rig.Report($"Cross traffic: route lost at {speed * 3.6f:F0} km/h, going straight, not braking");
            return;
        }
        Rig.Report($"Cross traffic: route lost at {speed * 3.6f:F0} km/h, braking until it is back");
        AudioHandler.Current.Play(DefaultAudio.Warning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "CrossTraffic.RouteLost",
            Title = "Route lost",
            Content = "Steer yourself. Slowing down.",
            CloseAfter = 4,
        });
    }

    private readonly RouteHold routeHold = new();

    // Route gone at town speed and nobody steering: stop and hold (see RouteHold). After lane keep,
    // so its state this tick counts.
    private void HoldRoute(List<Line> lines, GameTelemetryData data, bool route, float speed)
    {
        // Only where the route steers: lane assist follows it in these modes; with cruise control
        // alone you steer, route or none.
        bool steered = (int)ApplicationState.Current.DrivingMode >= 1;
        var r = routeHold.Step(new HoldView(clock.Elapsed.TotalSeconds, Allowed && steered, route, routeAt >= 0, speed,
            laneKeep.Now == LaneKeep.State.On, tollGuide.Now != TollGuide.State.Off || Wheel.Shared.Now(Wheel.Time) is Hand.Arrival or Hand.TightFit,
            MathF.Abs(data.truckFloat.userSteer) > 0.15f, Rig.YourThrottle(data) > 0.9f));
        if (r.Brake > brake)
        {
            // Harder than anything before it this tick: the reason the log and recordings give.
            brake = r.Brake;
            why = "route lost, nobody steering";
        }
        if (r.Panel != null) lines.Insert(0, new Line(r.Panel, Red));
        if (r.Note == null) return;
        Rig.Report($"Cross traffic: {r.Note}");
        if (!routeHold.Holding) return;
        AudioHandler.Current.Play(DefaultAudio.Warning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "CrossTraffic.RouteHold",
            Title = "Route lost: holding the truck",
            Content = "Nobody is steering. Steer, or press the throttle fully, to drive on.",
            CloseAfter = 6,
        });
    }

    private void AddToll(List<Line> lines, GameTelemetryData data, Unit truck, List<RoutePoint>? route)
    {
        float angle = truck.Heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);

        float? distance = null;
        ETS2LA.Game.SDK.Semaphore? gate = null;
        Vector3 middle = default, across = right;
        var found = new List<(float Away, ETS2LA.Game.SDK.Semaphore Light, Vector3 Centre, Vector3 Sideways, float Fit)>();
        foreach (var light in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? Array.Empty<ETS2LA.Game.SDK.Semaphore>())
        {
            if (light.type != ETS2LA.Game.SDK.SemaphoreType.GATE || light.position == Vector3.Zero) continue;
            Vector3 at = light.GetWorldCoordinates(), d = at - truck.Origin;
            if (MathF.Abs(d.Y) > 8f || d.Length() > 220f) continue;

            float away = Vector3.Dot(d, forward) - truck.Front;
            // What the game gives is the post. The arm reaches right from it, across the lane.
            float side = Vector3.Dot(d, right);
            Vector3 centre = at + right * 2.5f, sideways = right;
            if (route is { Count: > 1 })
            {
                int i = Enumerable.Range(0, route.Count).MinBy(n => Vector2.DistanceSquared(new(route[n].Position.X, route[n].Position.Z), new(at.X, at.Z)));
                var nearest = route[i];
                Vector3 along = route[Math.Min(i + 1, route.Count - 1)].Position - route[Math.Max(i - 1, 0)].Position;
                along.Y = 0;
                if (along.LengthSquared() < 0.01f) continue;
                along = Vector3.Normalize(along);
                sideways = new Vector3(-along.Z, 0, along.X);
                Vector3 post = at - nearest.Position;
                if (MathF.Abs(Vector3.Dot(post, along)) > 6f) continue; // beyond the route we have
                side = Vector3.Dot(post, sideways);
                away = nearest.Distance - truck.Front;
                centre = nearest.Position; // where your lane goes under the arm
            }
            // The post stands up to 6.5 m left of your lane's middle, or 4 m right.
            if (side < -6.5f || side > 4f) continue;

            if (away < Toll.Farthest - 1.5f || away > 180f) continue; // it may inch past where the game puts it
            found.Add((away, light, centre, sideways, MathF.Abs(side + 2.5f)));
        }
        // Several lanes of barriers side by side: of those level with each other, yours. Some
        // tolls have a second barrier just past the first: once the first is up, the next one
        // that is still down is what you stop for.
        var rows = new List<(float Away, ETS2LA.Game.SDK.Semaphore Light, Vector3 Centre, Vector3 Sideways, float Fit)>();
        foreach (var g in found.OrderBy(g => g.Away))
        {
            if (rows.Count > 0 && g.Away < rows[^1].Away + 8f)
            {
                var cur = rows[^1];
                bool better = g.Fit < cur.Fit;
                // Two arms in your lane, one up and one down (12 Dec 02:29: the game listed a closed arm 1.6 m before an
                // open one and the truck hit the closed one at 38 km/h): stop for the one that is down.
                if (MathF.Abs(g.Fit - cur.Fit) <= 1f && (Toll.State(cur.Light.state) == 3) != (Toll.State(g.Light.state) == 3)) better = Toll.State(cur.Light.state) == 3;
                if (better) rows[^1] = g;
                continue;
            }
            rows.Add(g);
        }
        if (rows.Count > 0)
        {
            var pick = rows.FirstOrDefault(r => Toll.State(r.Light.state) != 3 && r.Away < rows[0].Away + 80f);
            if (pick.Light == null) pick = rows[0];
            (distance, gate, middle, across) = (pick.Away, pick.Light, pick.Centre, pick.Sideways);
        }

        int gateState = gate == null ? 3 : Toll.State(gate.state);
        toll.Inch = !NearDestination; // a company's gate does not take Enter: do not creep into it
        var (amount, press) = toll.Step(clock.Elapsed.TotalSeconds, distance, gateState, gate?.time_remaining ?? 0f,
                                        Rig.Speed(data), Allowed, TollThrottleHeld(Rig.YourThrottle(data) > 0.5f),
                                        bodies.Any(b => Vector3.Dot(b.Position - truck.Origin, forward) - truck.Front is > -1f and < 12f
                                                        && MathF.Abs(Vector3.Dot(b.Position - truck.Origin, right)) < 2.2f));
        if (amount > 0f)
        {
            brake = MathF.Max(brake, amount);
            why = $"barrier {distance:F0} m ahead";
        }
        else if (amount < 0f) (creep, creepWhy) = (-amount, $"driving up to the barrier, {distance:F0} m");

        // Written down whenever the barrier changes, so a bad stop can be traced.
        string seen = gate == null ? "" : $"{gate.id}:{gate.state}";
        if (seen != gateSeen)
        {
            gateSeen = seen;
            if (gate != null)
                Logger.Info($"Cross traffic: barrier state {gate.state}, {gate.time_remaining:F1} s, {distance:F0} m ahead, at {Rig.Speed(data) * 3.6f:F0} km/h");
        }
        if (press)
        {
            _ = GameOutput.Current;
            Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
            {
                ChannelDefinition = enter,
                Properties = new ControlProperties { BooleanType = ControlBooleanType.TrueToToggle },
                Variables = new ControlVariables { activate = true },
            });
            tollTries++;
            Rig.Report($"Cross traffic: pressed Enter at a barrier {distance:F1} m ahead (try {tollTries})");
            if (toll.StopAt <= Toll.Farthest && !tollAsked && ++tollAtEnd >= 2)
            {
                tollAsked = true;
                AudioHandler.Current.Play(DefaultAudio.Warning);
                Rig.Report("Cross traffic: barrier still down, even this close: press Enter yourself");
            }
        }
        if (toll.GaveUp && gate != null && clock.Elapsed.TotalSeconds - tollNagAt > 30)
        {
            tollNagAt = clock.Elapsed.TotalSeconds;
            AudioHandler.Current.Play(DefaultAudio.Warning);
            Rig.Report($"Cross traffic: this barrier does not open ({tollTries} presses, from 5 m before it to {-Toll.Farthest:F1} m past): holding the truck, drive on yourself");
        }
        if (toll.GaveUp) lines.Insert(0, new Line("BARRIER DOES NOT OPEN: drive on yourself", Red));
        if (toll.StopAt != tollStopAt)
        {
            if (toll.StopAt < tollStopAt) Rig.Report($"Cross traffic: barrier still down after Enter: inching closer, to {toll.StopAt:F1} m");
            tollStopAt = toll.StopAt;
        }
        if (gate == null || gateState >= 2)
        {
            if (tollTries > 0 && gate != null) Rig.Report($"Cross traffic: barrier lifting after {tollTries} press(es), {distance:F1} m from it");
            tollTries = tollAtEnd = 0;
            tollAsked = false;
        }

        if (gate == null)
        {
            gateLine = null;
            return;
        }
        bool open = gateState == 3;
        lines.Add(new Line(open ? "Barrier open"
                         : gateState == 2 ? $"Barrier lifting: {gate.time_remaining:F0} s"
                         : $"Barrier closed, {distance:F0} m", open ? Green : Amber));
        middle.Y = truck.Origin.Y + 0.3f;
        gateColor = open ? 0x30FF30FF : 0xFF2020FF;
        gateLine = new[] { middle - across * 2.5f, middle + across * 2.5f };
    }

    private void AddCrossing(List<Line> lines, Crossing crossing, List<RoutePoint> route, List<Mover> movers,
                             GameTelemetryData data, float rigLength, float front)
    {
        float speed = Rig.Speed(data);
        float toEntry = crossing.Entry - front, toLine = (crossing.Line ?? crossing.Entry) - front;
        lines.Add(new Line(toLine > 0f ? $"INTERSECTION in {toLine:F0} m" : "IN INTERSECTION", White));

        bool roundabout = crossing.Ring != null;
        Vector3 at = roundabout ? crossing.Join : route.FirstOrDefault(r => r.Distance >= crossing.Entry).Position;
        if (!roundabout) crossing = crossing.With(SignAt(route, crossing, at));
        // The game reports working lights directly, which beats what the junction file says.
        if (LightsNear(at)) crossing = crossing with { Verdict = Verdict.Lights };

        var (verdict, color) = crossing.Verdict switch
        {
            Verdict.GiveWay when crossing.Sign == SignKind.Stop => ("STOP sign: give way", Red),
            Verdict.GiveWay when crossing.Sign == SignKind.GiveWay => ("GIVE WAY sign: give way", Red),
            Verdict.GiveWay => ("You are on a NON-PRIORITY road: give way", Red),
            Verdict.Priority when crossing.Sign == SignKind.Priority => ("PRIORITY road sign: yours", Green),
            Verdict.Priority => ("You are on the PRIORITY road", Green),
            Verdict.Lights => ("Traffic lights", Amber),
            Verdict.EnterRoundabout => ("Roundabout: give way to traffic on it", Amber),
            Verdict.InRoundabout => ("On the roundabout: you have priority", Green),
            _ => ("Priority not marked in map data: check signs", Amber),
        };
        lines.Add(new Line(verdict, color));
        Dictionary<From, Threat> threats;
        if (roundabout)
        {
            threats = new();
            if (Junction.Circulating(crossing.Ring!, crossing.Join, movers) is Threat circling)
                threats[circling.From] = circling;
        }
        else
        {
            lines.Add(new Line($"Your turn: {crossing.Turn.ToString().ToLowerInvariant()}", White));
            threats = Junction.CrossThreats(route, crossing, movers);
        }

        junctionAhead = toLine;
        bool confirmed = steady.Confirmed(clock.Elapsed.TotalSeconds, crossing.Verdict, at);
        if (!confirmed) lines.Add(new Line("Checking it is really there...", Grey));

        if (crossing.Verdict is Verdict.InRoundabout or Verdict.Lights)
        {
            Yield(data, false, -100f); // nothing to stop for: let go at once
        }
        else
        {
            lastDistance = toLine - 0.2f;
            Yield(data, (confirmed || yielding.Active)
                        && Junction.ShouldBrake(crossing, threats, speed, rigLength, front, yielding.Waited), lastDistance,
                  SomethingJustAhead(data, front) || threats.Values.Any(t => !t.Stopped && t.Seconds < 2.5f));
            if (yielding.Active && yielding.Waited is > 0f and < 20f)
                lines.Add(new Line($"Waiting {yielding.Waited:F0} s, inching after 20", Grey));
            if (yielding.Active)
                foreach (var t in threats.Values) brakingFor.Add(t.Id);
        }

        foreach (From from in roundabout ? new[] { From.Left } : new[] { From.Left, From.Right, From.Oncoming })
        {
            string name = from == From.Oncoming ? "Oncoming across you" : $"From {from.ToString().ToLowerInvariant()}";
            lines.Add(threats.TryGetValue(from, out var t)
                ? new Line($"{name}: {t.Distance:F0} m, {t.Seconds:F0} s", Amber)
                : new Line($"{name}: nothing coming", Grey));
        }

        bool wait = Junction.MustWait(crossing, threats, speed, rigLength, front, yielding.Waited);
        if (crossing.Verdict != Verdict.Lights)
            lines.Add(toLine < -1f && !roundabout ? new Line("Already in it: keep going", wait ? Amber : Green)
                    : wait ? new Line(">> WAIT <<", Red)
                    : new Line("Clear to go", Green));

        // For checking against what you see in game.
        if (!roundabout)
            lines.Add(new Line($"Sign: {(crossing.Sign == SignKind.None ? "none found" : crossing.Sign.ToString())}, " +
                               $"file: yours {crossing.Ours}, crossing {crossing.Theirs}", Grey));

        string summary = $"{crossing.Verdict}, sign {crossing.Sign}, yours {crossing.Ours}, crossing {crossing.Theirs}";
        if (summary != lastLogged)
        {
            lastLogged = summary;
            Logger.Info($"Cross traffic: {summary}");
        }
    }

    // The sign for your approach. Kept while you get close, as it drops out of view behind you.
    private SignKind SignAt(List<RoutePoint> route, Crossing crossing, Vector3 at)
    {
        SignKind kind = Signs.ForApproach(route, crossing.Entry, SignsNear(at));
        if (kind != SignKind.None) remembered = (at, crossing.Heading, kind);
        else if (Vector3.Distance(at, remembered.At) < 20f && Vector3.Dot(crossing.Heading, remembered.Heading) > 0.7f)
            kind = remembered.Kind;
        return kind;
    }

    private List<RoadSign> SignsNear(Vector3 at)
    {
        if (Vector3.Distance(at, nearby.At) < 10f) return nearby.Signs;
        try
        {
            var game = ApplicationState.Current.RunningGame;
            MapData? map = game?.GetMapData();
            IFileSystem? files = game?.GetFileSystem();
            if (map == null || files == null) return new();

            if (signTable == null)
            {
                var table = new Dictionary<string, SignKind>();
                foreach (string file in files.GetFiles("/def/world"))
                {
                    string name = file[(file.LastIndexOf('/') + 1)..];
                    if (!name.StartsWith("sign") || name.StartsWith("sign_board")) continue;
                    foreach (var (token, kind) in Signs.Parse(files.ReadAllText(file))) table[token] = kind;
                }
                Logger.Info($"Cross traffic: knows {table.Count} kinds of priority sign");
                signTable = table;
            }

            var found = new List<RoadSign>();
            foreach (var node in map.Nodes.Within(at.X - 80, at.Z - 80, at.X + 80, at.Z + 80))
            {
                if (node.ForwardItem is TruckLib.ScsMap.Sign sign && signTable.TryGetValue(sign.Model.ToString(), out SignKind kind))
                    found.Add(new RoadSign(kind, node.Position, Vector3.Transform(-Vector3.UnitZ, node.Rotation)));
            }
            nearby = (at, found);
            return found;
        }
        catch (Exception ex)
        {
            Logger.Warn($"Cross traffic: could not read road signs: {ex.Message}");
            nearby = (at, new()); // do not retry every tick
            return nearby.Signs;
        }
    }

    private static bool LightsNear(Vector3 junction)
    {
        var lights = SemaphoreProvider.Current.GetCurrentData()?.semaphores;
        return lights != null && lights.Any(light =>
        {
            if (light.type != ETS2LA.Game.SDK.SemaphoreType.TRAFFICLIGHT) return false;
            // Switched off or flashing: the signs apply.
            if (light.state is (int)TrafficLightState.OFF or (int)TrafficLightState.SLEEP) return false;
            Vector3 d = light.GetWorldCoordinates() - junction;
            return MathF.Abs(d.Y) < 12f && new Vector2(d.X, d.Z).Length() < 40f;
        });
    }

    // Whatever of ours had the wheel: back to the middle, the game keeps the last steering it was sent.
    private void WheelBack()
    {
        var hand = Wheel.Shared.Now(Wheel.Time);
        if (hand is Hand.None or Hand.Arrival or Hand.TightFit) return;
        Wheel.Shared.Leave(hand, Wheel.Time);
        Events.Current.Publish<ControlEvent>(GameOutput.Current.EventString, new ControlEvent
        {
            ChannelDefinition = steerChannel,
            Properties = new ControlProperties { Weight = 100f },
            Variables = new ControlVariables { steering = 0f },
        });
    }

    protected override void Failing() { LetGo(); WheelBack(); }

    private void LetGo()
    {
        if (!wasBraking) return;
        wasBraking = false;
        Pedal.Release(channel);
        Logger.Info("Cross traffic: brake released");
    }

    // Collision warning and braking. Needs no route and works with assists off.
    private void AddCollision(List<Line> lines, GameTelemetryData data, Unit truck, float rigLength)
    {
        double now = clock.Elapsed.TotalSeconds;
        float heading = truck.Heading, speed = Rig.Speed(data);

        // How fast you are turning, right positive. Game heading grows to the left.
        double elapsed = now - turning.Time;
        if (elapsed >= 0.15)
        {
            float change = heading - turning.Heading;
            change -= MathF.Round(change);
            float rate = elapsed > 1 ? 0f : (float)(-change * MathF.Tau / elapsed);
            turning = (heading, now, float.Lerp(turning.Rate, Math.Clamp(rate, -0.8f, 0.8f), 0.6f));
        }

        double since = now - climbing.Time;
        if (since >= 0.5)
        {
            float rate = since > 2 ? 0f : (float)((truck.Origin.Y - climbing.Height) / since);
            climbing = (truck.Origin.Y, now, Math.Clamp(rate, -3f, 3f));
        }

        float angle = heading * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var me = new Self(truck.Origin + forward * truck.Front, forward, speed, turning.Rate, climbing.Rate);
        bool reversing = data.truckInt.gear < 0 || speed < 0f;

        List<Vector3[]> allLanes = LanesNear(me.Front);
        // With the route gone and your indicator on, the green line moves over into that lane,
        // over about a second of driving: it is usually the last moment. The GPS picks the branch at forks.
        var gps = GpsAhead(me.Front);
        List<Vector3[]> lanes = lanesOpen = OpenLanes(allLanes, me.Front, gps, now);
        double lineFrom = clock.Elapsed.TotalSeconds;
        bool routeGone = now - routeSeenAt > 0.5;
        int blink = Rig.Blinker(data);
        LearnWays(allLanes, me, now);
        LanePath? lane = LanePath.Follow(lanes, me.Front, forward, 220f, gps == null ? blink : 0, gps,
                                         change: routeGone ? blink : 0, over: Math.Clamp(speed * 1.1f, 6f, 25f), way: WayOf);
        // With the route gone, stay on the line the truck is on instead of looking for one afresh.
        lane = heldLine.Pick(lane, !routeNow && Allowed && !reversing, blink, me.Front, forward, speed);
        // In the oncoming lane: under the bumper runs one that is driven the other way, and yours is to the right of it.
        ownSide = !Rig.PassingOpposite && LaneWays.On(allLanes, me.Front, forward) is { } under && WayOf(under.Lane) is var runs && runs != 0 && runs > 0 != under.Along
                  && RoadHelp.OverLine(allLanes.Where(centres.ContainsKey).Select(l => (l, centres[l])), me.Front, forward) is { Left: >= 2.2f } side ? side.Home : null;
        if (ownSide != null) wrongLaneAt = now;
        lane = Desire(lines, data, me, lanes, blink, now) ?? lane;
        lane = OnShoulder(lines, data, me, truck, rigLength, lanes, lane, gps, now) ?? lane;
        if (clock.Elapsed.TotalSeconds - lineFrom > 0.06 && now - slowToldAt > 60)
        {
            slowToldAt = now;
            Rig.Report($"Cross traffic: finding the green line took {(clock.Elapsed.TotalSeconds - lineFrom) * 1000:F0} ms among {lanes.Count} lanes");
        }
        LanePath? TheirLane(Body other)
        {
            Vector3 going = other.Going;
            return going == Vector3.Zero ? null : LanePath.Follow(lanes, other.Position, going, 120f, way: WayOf);
        }
        // Where your own lane is, even while you are over the line passing someone.
        var over = RoadHelp.OverLine(lanes.Where(centres.ContainsKey).Select(l => (l, centres[l])), me.Front, forward);
        halfOver = over is { Left: >= 2f };
        LanePath? home = over is { } o ? LanePath.Follow(lanes, o.Home, forward, 400f, way: WayOf) : null;

        // Traffic on its own side is only your business once you are half over, or turning across it.
        bool turningLeft = Rig.Blinker(data) < 0 && speed < 11f;
        List<Body> heeded = halfOver || turningLeft ? bodies
            : bodies.Where(b => !RoadHelp.KeepsToItsSide(b, home ?? lane, forward)).ToList();

        // Under traffic lights the lights decide who goes: only what is in your own path is your business.
        // (12 Dec: warnings for oncoming and crossing traffic at green, 12:43 among them.)
        var (lit, litText) = LightsAhead(me.Front, forward);
        if (lit)
        {
            Vector3 rightHand = new(-forward.Z, 0, forward.X);
            bool InPath(Body b)
            {
                Vector3 d = b.Position - me.Front;
                if (lane?.Locate(b.Position) is { } spot) return spot.Along > 0f && MathF.Abs(spot.Side) <= 2.6f;
                return Vector3.Dot(d, forward) > 0f && MathF.Abs(Vector3.Dot(d, rightHand)) <= 3.5f;
            }
            heeded = heeded.Where(InPath).ToList();
        }
        Hit? hit = reversing ? null : Aeb.Predict(me, heeded, lane, TheirLane);
        if (!reversing && lane != null) AddRoadHelp(lines, data, me, lane, TheirLane, rigLength);
        // With two lanes your way you pass in the other one: no strip, no oncoming sums.
        bool wide = RoadHelp.MoreLanesYourWay(lanes.Where(centres.ContainsKey).Select(l => (l, centres[l])), me.Front, forward);
        AddOvertake(lines, data, me, reversing ? null : home, rigLength, wide);
        var (warn, amount) = aeb.Step(now, hit, speed, Rig.YourThrottle(data) > 0.9f);
        bool held = aeb.Hold(speed, amount, !reversing && Aeb.StoppedAhead(me, heeded, lane), Rig.YourThrottle(data) > 0.9f);
        Hit? left = !reversing && Rig.Blinker(data) < 0 ? Aeb.OncomingOnLeft(me, heeded, lane) : null;
        // Turning left at your own wish: wait short of the turn while something is coming.
        if (desire.Now == TurnDesire.State.Going && desire.Side < 0 && desire.Exit is > -2f and { } turnIn
            && (left is { Seconds: < 7f } || Aeb.OncomingOnLeft(me, bodies, lane) is { Seconds: < 7f })
            && turnIn < speed * speed / 4f + 8f)
        {
            brake = MathF.Max(brake, speed < 0.5f ? 0.15f : Math.Clamp(speed * speed / (2f * MathF.Max(turnIn - 2f, 1f)) / 25f, 0.1f, 0.5f));
            why = "turning left: letting oncoming traffic pass";
            lines.Add(new Line("DESIRE: waiting for oncoming traffic", Amber));
        }

        seen = new Seen(me, hit, lane);
        diary.WarnWhy = hit == null ? "" : Describe(me, hit, lane) + (lit ? $"; {litText}" : "") + $"; {hit.Value.Seconds:F1} s, closing {hit.Value.Closing * 3.6f:F0} km/h"
                                              + (bodies.FirstOrDefault(b => b.Id == hit.Value.Id) is { Id: > 0 } w ? $", it does {Vector3.Dot(w.Velocity, forward) * 3.6f:F0} km/h along your way" : "");

        if (amount > 0f)
        {
            brake = MathF.Max(brake, amount);
            brakingFor.Add(hit?.Id ?? -1);
            why = "collision ahead" + Describe(me, hit, lane);
        }
        if (held)
        {
            brake = MathF.Max(brake, 0.5f);
            why = "holding: stopped vehicle just ahead";
            lines.Add(new Line("HOLDING: stopped vehicle just ahead", Amber));
        }
        if (warn && hit != null) lines.Add(new Line($"COLLISION RISK: {hit.Value.Seconds:F1} s", Red));
        else lines.Add(new Line("Collision watch: clear", Grey));
        if (left != null) lines.Add(new Line($"ONCOMING on your left: {left.Value.Seconds:F0} s", Red));

        var ids = new List<int>();
        if (warn && hit != null) ids.Add(hit.Value.Id);
        if (left != null) ids.Add(left.Value.Id);
        Events.Current.Publish<int[]>("CrossTraffic.Threats", ids.ToArray());
        Events.Current.Publish<Vector3[][]>("CrossTraffic.RoadLines", roadLines);
        Events.Current.Publish<Vector3[]>("CrossTraffic.MyLane", lane?.Points.ToArray() ?? Array.Empty<Vector3>());
        Events.Current.Publish<Vector3[]>("CrossTraffic.Gps", gps?.Take(25).ToArray() ?? Array.Empty<Vector3>());

        if (ids.Count == 0 || now - warnedAt < 1.5) return;
        warnedAt = now;
        AudioHandler.Current.Play(warn ? DefaultAudio.Warning : DefaultAudio.SoftWarning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "CrossTraffic.HeadOn",
            Title = warn ? "Collision risk" : "Oncoming on your left",
            Content = amount > 0f ? "Braking" : warn ? "Brake now" : "Wait before crossing",
            CloseAfter = 2,
        });
    }

    // Easing off early, letting others in and judging an overtake. Brakes only with assists on.
    private void AddRoadHelp(List<Line> lines, GameTelemetryData data, Self me, LanePath lane,
                             Func<Body, LanePath?> theirLane, float rigLength)
    {
        double now = clock.Elapsed.TotalSeconds;
        float speed = me.Speed, ease = 0f;
        int easingFor = 0;

        var jam = RoadHelp.Jam(lane, bodies, speed);
        // The same vehicle has to stay the problem: a glimpse of another is not worth a stab at the brake.
        if (jam == null) jamSince = -1;
        else if (jamSince < 0 || jam.Value.Id != jamId) (jamSince, jamId) = (now, jam.Value.Id);
        if (jam is { } slow && now - jamSince >= 0.8)
        {
            lines.Add(new Line($"SLOW TRAFFIC ahead: {slow.Gap:F0} m", Amber));
            (ease, easingFor) = (slow.Brake, slow.Id);
            why = $"slow traffic {slow.Gap:F0} m ahead";
        }

        if (MathF.Abs(me.TurnRate) < 0.15f && RoadHelp.MergingIn(lane, me.Front, me.Forward, bodies, theirLane, speed, rigLength) is { } merger)
        {
            lines.Add(new Line("Letting a vehicle merge in", Amber));
            if (ease < 0.12f)
            {
                (ease, easingFor) = (0.12f, merger.Id);
                why = "letting a vehicle merge";
            }
        }

        // Your foot on the throttle says no thank you.
        if (Rig.YourThrottle(data) > 0.5f) easeMutedUntil = now + 8;
        if (ease > 0f && Allowed && now >= easeMutedUntil)
        {
            brake = MathF.Max(brake, ease);
            brakingFor.Add(easingFor);
        }
    }

    // Oncoming traffic and the space to pull into, for the panel and the window's map.
    private void AddOvertake(List<Line> lines, GameTelemetryData data, Self me, LanePath? home, float rigLength, bool wide)
    {
        var slot = Array.Empty<Vector3>();
        string text = "";
        int level = 0; // 0 information, 1 room, 2 don't

        if (home != null && home.Points.Count > 1)
        {
            var right = new Vector3(-me.Forward.Z, 0, me.Forward.X);
            var cars = new Dictionary<int, Ahead>();
            float oncoming = float.MaxValue, oncomingSpeed = 0f;
            int oncomingId = -1;
            foreach (var body in bodies)
            {
                if (MathF.Abs(body.Position.Y - me.Front.Y) > 12f || home.OtherLevel(body.Position)) continue;
                // Beside or behind your cab the road is as good as straight.
                float straight = Vector3.Dot(body.Position - me.Front, me.Forward);
                float along = straight, side = Vector3.Dot(body.Position - home.Points[0], right);
                var direction = new Vector2(me.Forward.X, me.Forward.Z);
                if (straight >= 3f)
                {
                    if (home.Locate(body.Position) is not { } spot) continue;
                    (along, side, direction) = spot;
                }
                float theirs = Vector2.Dot(new Vector2(body.Velocity.X, body.Velocity.Z), direction);

                if (MathF.Abs(side) <= 2.6f && theirs > -1f && along + body.Length / 2 > -rigLength)
                {
                    var car = new Ahead(along - body.Length / 2, along + body.Length / 2, MathF.Max(theirs, 0f));
                    cars[body.Id] = cars.TryGetValue(body.Id, out var seen)
                        ? new Ahead(MathF.Min(seen.Rear, car.Rear), MathF.Max(seen.Front, car.Front), car.Speed)
                        : car;
                }
                // The first one coming. One swinging off the road is leaving, so the next counts.
                else if (side is > -7f and < -2f && theirs < -3f && along > -5f && along < oncoming
                         && -theirs > 0.85f * new Vector2(body.Velocity.X, body.Velocity.Z).Length())
                {
                    (oncoming, oncomingSpeed, oncomingId) = (MathF.Max(along, 0f), -theirs, body.Id);
                }
            }

            // Speed averaged over a few seconds: single readings jump about.
            if (oncomingId >= 0)
            {
                oncomingPace = oncomingId == pacedId ? float.Lerp(oncomingPace, oncomingSpeed, 0.08f) : oncomingSpeed;
                (pacedId, oncomingSpeed) = (oncomingId, oncomingPace);
            }
            float meeting = oncoming == float.MaxValue ? float.MaxValue
                          : oncoming / (oncomingSpeed + MathF.Max(me.Speed, 0f));
            string coming = oncoming == float.MaxValue ? "" : $" ({oncoming:F0} m at {oncomingSpeed * 3.6f:F0} km/h)";
            if (!wide && RoadHelp.FindGap(cars.Values, rigLength, me.Speed, data.truckFloat.speedLimit, oncoming, oncomingSpeed, bobtail) is { } gap)
            {
                var points = new List<Vector3>();
                for (float d = gap.From; d <= gap.To; d += 3f)
                {
                    Vector2 p = home.At(d).Position;
                    points.Add(new Vector3(p.X, me.Front.Y, p.Y));
                }
                slot = points.ToArray();
                (text, level) = !gap.Safe ? ($"DON'T OVERTAKE: oncoming in {gap.Meet:F0} s, need {gap.Seconds:F0} s{coming}", 2)
                    : gap.Meet < float.MaxValue ? ($"Room: need {gap.Seconds:F0} s, oncoming in {gap.Meet:F0} s{coming}", 1)
                    : ($"Need {gap.Seconds:F0} s, {gap.Metres:F0} m. No oncoming seen", 0);
            }
            else if (!wide && meeting < 20f)
            {
                text = $"Oncoming traffic in {meeting:F0} s";
            }

            // Already half over with someone coming: say so out loud.
            double now = clock.Elapsed.TotalSeconds;
            if (halfOver && meeting < 6f && now - warnedAt >= 1.5)
            {
                warnedAt = now;
                text = $"ONCOMING in {meeting:F0} s: get back in";
                level = 2;
                AudioHandler.Current.Play(DefaultAudio.Warning);
            }
        }

        (slot, text, level) = calm.Show(clock.Elapsed.TotalSeconds, me.Speed, slot, text, level);
        if (text.Length > 0) lines.Add(new Line(text, level == 2 ? Red : level == 1 ? Green : White));
        Events.Current.Publish<(Vector3[], string, int)>("CrossTraffic.Overtake", (slot, text, level));
    }

    /// <summary>Is a traffic light that is working just ahead (so the lights decide who goes), and a line for the log.</summary>
    private static (bool Lit, string Text) LightsAhead(Vector3 front, Vector3 forward, float reach = 45f)
    {
        var lights = SemaphoreProvider.Current.GetCurrentData()?.semaphores;
        if (lights == null) return (false, "");
        var right = new Vector3(-forward.Z, 0, forward.X);
        (float Ahead, int State)? nearest = null;
        foreach (var light in lights)
        {
            if (light.type != ETS2LA.Game.SDK.SemaphoreType.TRAFFICLIGHT || light.position == Vector3.Zero) continue;
            if (light.state is (int)TrafficLightState.OFF or (int)TrafficLightState.SLEEP) continue;
            Vector3 d = light.GetWorldCoordinates() - front;
            float ahead = Vector3.Dot(d, forward);
            if (MathF.Abs(d.Y) > 8f || ahead is < -3f || ahead > reach || MathF.Abs(Vector3.Dot(d, right)) > 30f) continue;
            if (nearest == null || ahead < nearest.Value.Ahead) nearest = (ahead, light.state);
        }
        if (nearest is not { } n) return (false, "");
        string state = n.State switch { 8 => "green", 4 => "orange to green", 2 => "red", 1 => "orange to red", _ => $"state {n.State}" };
        return (true, $"traffic light {n.Ahead:F0} m ahead, {state}");
    }

    // For the log, so a wrong brake can be traced.
    private string Describe(Self me, Hit? hit, LanePath? lane)
    {
        if (hit == null) return "";
        Body other = bodies.FirstOrDefault(b => b.Id == hit.Value.Id);
        var right = new Vector3(-me.Forward.Z, 0, me.Forward.X);
        Vector3 d = other.Position - me.Front;
        return $": vehicle {Vector3.Dot(d, me.Forward):F0} m ahead, {Vector3.Dot(d, right):F1} m to the right, " +
               (lane?.Locate(other.Position) is var (_, side, _) ? $"{side:F1} m from your lane" : "no lane to go by");
    }

    // Centre lines of every lane around you, from roads and junctions.
    private volatile ETS2LA.Game.SDK.NavigationData? navigation;
    private (double T, Vector3 At, List<Vector3>? Line) gpsLine = (-10, default, null);
    private volatile float gpsLeft = float.MaxValue;   // GPS metres to the destination
    /// <summary>Near your destination a barrier is its gate (a company yard), not a toll booth: no steering at it, no inching.</summary>
    private bool NearDestination => gpsLeft < 350f || clock.Elapsed.TotalSeconds - nearDestAt < 90;
    private double nearDestAt = -1000;   // when the GPS last said the destination was close (it drops the route on arrival)

    private void OnNavigation(ETS2LA.Game.SDK.NavigationData data) => navigation = data;

    /// <summary>The game's GPS route from here on, as map points, or null if none.</summary>
    private List<Vector3>? GpsAhead(Vector3 at)
    {
        double now = clock.Elapsed.TotalSeconds;
        if (now - gpsLine.T < 1 && Vector3.Distance(at, gpsLine.At) < 30f) return gpsLine.Line;
        List<Vector3>? line = null;
        try
        {
            MapData? map = ApplicationState.Current.RunningGame?.GetMapData();
            if (navigation?.entries is { Length: > 1 } entries && map != null)
            {
                var nodes = entries.OrderByDescending(e => e.distanceToEnd)
                                   .Select(e => (P: map.Nodes.TryGetValue(e.nodeUid, out var n) ? (Vector3?)new Vector3(n.Position.X, n.Position.Y, n.Position.Z) : null, Left: e.distanceToEnd))
                                   .Where(n => n.P != null).Select(n => (P: n.P!.Value, n.Left)).ToList();
                var points = nodes.Select(n => n.P).ToList();
                if (points.Count > 1)
                {
                    int here = Enumerable.Range(0, points.Count).MinBy(i => Vector2.DistanceSquared(new(points[i].X, points[i].Z), new(at.X, at.Z)));
                    gpsLeft = nodes[here].Left;
                    gpsNodes = nodes.Skip(Math.Max(here - 1, 0)).ToArray();
                    line = points.Skip(Math.Max(here - 2, 0)).Take(60).ToList();
                    if (line.Count < 2 || Vector2.Distance(new(points[here].X, points[here].Z), new(at.X, at.Z)) > 400f) line = null;
                }
            }
        }
        catch { line = null; }
        if (line == null) (gpsLeft, gpsNodes) = (float.MaxValue, Array.Empty<(Vector3, float)>());
        else if (gpsLeft < 350f) nearDestAt = now;
        gpsLine = (now, at, line);
        return line;
    }

    private List<Vector3[]> LanesNear(Vector3 at)
    {
        if (Vector3.Distance(at, lanesAround.At) < 40f) return lanesAround.Lines;
        try
        {
            MapData? map = ApplicationState.Current.RunningGame?.GetMapData();
            if (map == null) return new();

            var items = new Dictionary<ulong, MapItem>();
            foreach (var node in map.Nodes.Within(at.X - 400, at.Z - 400, at.X + 400, at.Z + 400))
                foreach (var side in new[] { node.ForwardItem, node.BackwardItem })
                    if (side is Road or Prefab) items[((MapItem)side).Uid] = (MapItem)side;

            if (laneLines.Count > 8000) { laneLines.Clear(); centres.Clear(); kinds.Clear(); driven.Clear(); strips.Clear(); hidden.Clear(); }
            var lines = new List<Vector3[]>();
            var drawn = new List<Vector3[]>();
            foreach (var (uid, item) in items)
            {
                if (!laneLines.TryGetValue(uid, out var own)) lock (FileCaches.Gate) laneLines[uid] = own = LinesOf(item);
                lines.AddRange(own);
                // Roads show their lane edges, junctions the ways through them.
                drawn.AddRange(item is Road ? own.SelectMany(line => new[] { Beside(line, -2.25f), Beside(line, 2.25f) }) : own);
            }
            roadLines = drawn.ToArray();
            lanesAround = (at, lines);
            stripsNear = lines.Where(strips.ContainsKey).Select(l => strips[l]).ToList();
            hiddenNear = lines.Where(hidden.Contains).ToList();
        }
        catch (Exception ex)
        {
            Logger.Warn($"Cross traffic: could not read lanes: {ex.Message}");
            lanesAround = (at, new()); // do not retry every tick
        }
        return lanesAround.Lines;
    }

    private static Vector3[] Beside(Vector3[] line, float metres) => line.Select((point, i) =>
    {
        Vector3 along = line[Math.Min(i + 1, line.Length - 1)] - line[Math.Max(i - 1, 0)];
        var across = new Vector2(-along.Z, along.X);
        if (across.LengthSquared() < 1e-4f) return point;
        across = Vector2.Normalize(across) * metres;
        return point + new Vector3(across.X, 0, across.Y);
    }).ToArray();

    // The road's emergency lane on this side, if a truck fits on it.
    private void AddStrip(Road road, List<Vector3[]> lanes, bool twoWay, bool listedRight)
    {
        var (outer, driven, right) = Shoulder.Outer(lanes, road.InterpolateCurve(0.5f).Position, twoWay, listedRight);
        string type = road.RoadType.ToString();
        if (!spaces.TryGetValue(type, out var space))
        {
            var unit = ETS2LA.Game.SiiFiles.SiiFileHandler.Current.GetRoadUnit("road." + type);      // the units carry the game's full name
            float Of(string key) => unit != null && unit.Attributes.TryGetValue(key, out var v)
                && float.TryParse(Convert.ToString((object)v, System.Globalization.CultureInfo.InvariantCulture), System.Globalization.CultureInfo.InvariantCulture, out float f) ? f : 0f;
            spaces[type] = space = (Of("shoulder_space_right"), Of("shoulder_space_left"));
        }
        var half = right ? road.Right : road.Left;
        float width = Shoulder.Usable(right ? space.Right : space.Left, half.ShoulderBlocked,
            half.Railings.Models.Where(m => m.Model.ToString() is { Length: > 0 }).Select(m => m.Offset));
        if (width < Shoulder.Needed) return;
        strips[outer] = new Strip(driven, Shoulder.LaneHalf + width / 2f, width);
    }

    private List<Vector3[]> LinesOf(MapItem item)
    {
        var lines = new List<Vector3[]>();
        try
        {
            if (item is Road road)
            {
                var parsed = new ParsedRoad(road);
                int steps = (int)Math.Clamp(road.Length / 4f, 2f, 60f);
                bool off = ClosedRoads.Hidden(road.ShowInUiMap, road.AiVehicles, road.RoadType.ToString());
                bool twoWay = parsed.GetLaneCount(Side.Left) > 0 && parsed.GetLaneCount(Side.Right) > 0;
                foreach (Side side in new[] { Side.Left, Side.Right })
                {
                    var mine = new List<Vector3[]>();
                    for (int i = 0; i < parsed.GetLaneCount(side); i++)
                    {
                        var line = Enumerable.Range(0, steps + 1)
                            .Select(k => parsed.InterpolateLane((float)k / steps, side, i).Position).ToArray();
                        lines.Add(line);
                        mine.Add(line);
                        if (off) hidden.Add(line);
                        kinds[line] = !twoWay ? 0 : side == Side.Right ? LaneWays.RightHalf : LaneWays.LeftHalf;
                        if (twoWay)
                            centres[line] = Enumerable.Range(0, steps + 1)
                                .Select(k => road.InterpolateCurve((float)k / steps).Position).ToArray();
                    }
                    if (mine.Count == 0) continue;
                    int way = LaneWays.Driven(Shoulder.Outer(mine, road.InterpolateCurve(0.5f).Position, twoWay, side == Side.Right).Right, road.LeftHandTraffic);
                    foreach (var l in mine) driven[l] = way;
                    if (!off && !road.LeftHandTraffic)
                        try { AddStrip(road, mine, twoWay, side == Side.Right); }
                        catch { } // a road mod without the usual definitions: no emergency lane, but keep its lanes
                }
            }
            else if (item is Prefab prefab)
            {
                var parsed = new ParsedPrefab(prefab);
                Func<Vector3, Vector3>? toWorld = PrefabGeometry.WorldTransform(parsed);
                if (toWorld != null && parsed.Descriptor != null)
                    foreach (var curve in parsed.Descriptor.NavCurves)
                    {
                        var line = PrefabGeometry.Sample(curve, toWorld).ToArray();
                        lines.Add(line);
                        kinds[line] = LaneWays.Junction;
                    }
            }
        }
        catch { } // an odd piece just has no lanes
        return lines;
    }

    private void RegisterRenderer()
    {
        if (rendererRegistered || OverlayHandler.Current.AR == null) return;
        OverlayHandler.Current.AR.RegisterRenderCallback(new ARRenderCallback
        {
            Definition = new ARRendererDefinition { Name = RendererName },
            Render3D = DrawBoxes,
        });
        rendererRegistered = true;
    }

    // A red box round each vehicle being braked for, read fresh every frame so it stays on it.
    private void DrawBoxes()
    {
        int[] ids = boxed;
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        var ar = OverlayHandler.Current.AR;
        if (ar != null && gateLine is { } line) ar.Draw3DLine(line[0], line[1], gateColor, 5f);
        if (ids.Length == 0 || traffic == null || ar == null) return;

        const uint edge = 0xFF2020FF, fill = 0x552020FF;
        Vector3 truck = CameraProvider.Current.GetCurrentData().truckPosition;
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero || !ids.Contains(vehicle.id)) continue;
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
            {
                if (part.Position == Vector3.Zero) continue;
                Vector3[] low = part.GetCornersOnGround().ToArray();
                var up = new Vector3(0, MathF.Max(part.Size.Y, 1.5f), 0);
                for (int i = 0; i < 4; i++)
                {
                    Vector3 a = low[i], b = low[(i + 1) % 4];
                    ar.Draw3DLine(a, b, edge, 3f);
                    ar.Draw3DLine(a + up, b + up, edge, 3f);
                    ar.Draw3DLine(a, a + up, edge, 3f);
                }
                // Shade the end facing you.
                var (p, q) = Vector3.Distance(low[0], truck) < Vector3.Distance(low[3], truck) ? (low[0], low[1]) : (low[3], low[2]);
                ar.Draw3DQuad(p, q, q + up, p + up, fill, filled: true);
            }
        }
    }

    private void NoteLiveLights()
    {
        var lights = SemaphoreProvider.Current.GetCurrentData()?.semaphores;
        if (lights != null && lights.Any(l => l.type == ETS2LA.Game.SDK.SemaphoreType.TRAFFICLIGHT && l.position != Vector3.Zero))
            liveLights = true;
    }

    private static bool Allowed => ApplicationState.Current.EnableAssists;

    // Emergency braking sleeps at walking pace, so creeping checks for itself.
    private bool SomethingJustAhead(GameTelemetryData data, float front)
    {
        float angle = (float)data.truckPlacement.rotation.X * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
        var right = new Vector3(-forward.Z, 0, forward.X);
        Vector3 bumper = data.truckPlacement.coordinate.ToVector3() + forward * front;
        return bodies.Any(body =>
        {
            Vector3 half = body.Axis == Vector3.Zero ? Vector3.Zero : Vector3.Normalize(body.Axis) * (body.Length / 2);
            return new[] { body.Position - half, body.Position, body.Position + half }.Any(p =>
                Vector3.Dot(p - bumper, forward) is > -1f and < 5f && MathF.Abs(Vector3.Dot(p - bumper, right)) < 2.2f);
        });
    }

    private void Yield(GameTelemetryData data, bool wanted, float distance, bool hold = false)
    {
        float? amount = yielding.Step(clock.Elapsed.TotalSeconds, wanted, distance, Rig.Speed(data),
                                      Allowed, Rig.YourThrottle(data) > 0.5f, hold);
        if (amount is float a)
        {
            if (a < 0f) (creep, creepWhy) = (-a, "inching into the junction");
            else brake = MathF.Max(brake, a);
            why = $"{distance:F1} m before the crossing road";
        }
    }

    private void AddHeadOn(List<Line> lines, List<RoutePoint> route, List<Mover> movers,
                           float front, GameTelemetryData data, int blinker)
    {
        float speed = Rig.Speed(data);
        Threat? headOn = Junction.Oncoming(route, front, speed, 0, movers);
        // Must stay that way for a moment, so a single odd reading does nothing.
        if (headOn is not { Seconds: < 4f }) headOnSince = -1;
        else if (headOnSince < 0) headOnSince = clock.Elapsed.TotalSeconds;
        bool urgent = headOnSince >= 0 && clock.Elapsed.TotalSeconds - headOnSince >= 0.4;

        double now = clock.Elapsed.TotalSeconds;

        lines.Add(headOn is { Seconds: < 8f } h
            ? new Line($"HEAD-ON in your lane: {h.Distance:F0} m, {h.Seconds:F0} s", urgent ? Red : Amber)
            : new Line("Head-on: your lane is clear", Grey));

        // Indicating towards a lane with traffic coming: do not pull out.
        Threat? beside = blinker == 0 ? null : Junction.Oncoming(route, front - 20f, speed, blinker, movers);
        bool pullingOut = beside is { Seconds: < 9f };
        if (pullingOut)
            lines.Add(new Line($"DON'T PULL OUT: oncoming in {beside!.Value.Seconds:F0} s", Red));

        // No noise about the other direction while you are on your own side.
        if (!halfOver || (!urgent && !pullingOut) || now - warnedAt < 1.5) return;
        warnedAt = now;
        AudioHandler.Current.Play(urgent ? DefaultAudio.Warning : DefaultAudio.SoftWarning);
        NotificationHandler.Current.SendNotification(new Notification
        {
            Id = "CrossTraffic.HeadOn",
            Title = urgent ? "Head-on traffic" : "Oncoming traffic",
            Content = urgent ? "Vehicle coming at you in your lane" : "Do not pull out yet",
            CloseAfter = 2,
        });
    }

    private static List<RoutePoint> SampleRoute(PlannedPathData planned, Vector3 truck, float ahead = LookAhead)
    {
        var route = new List<RoutePoint>();
        float here = planned.GetFactorForPoint(truck) * planned.TotalLength;
        for (float s = -20f; s <= ahead; s += Step)
        {
            float at = here + s;
            if (at < 0 || at > planned.TotalLength) continue;
            try
            {
                var point = planned.InterpolateDist(at, affectLaneChange: false);
                if (point != null) route.Add(new RoutePoint(point.Value.Position, s));
            }
            catch { } // the path can end mid-item
        }
        return route;
    }

    private List<Mover> ReadMovers(Vector3 truck)
    {
        var movers = new List<Mover>();
        bodies.Clear();
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return movers;

        double now = clock.Elapsed.TotalSeconds;
        var still = new List<Box>();
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero) continue;
            Mover mover = tracker.Update(vehicle.id, vehicle.Position, now);
            if (Vector3.Distance(vehicle.Position, truck) >= 200f) continue;
            movers.Add(mover);
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
            {
                if (part.Position == Vector3.Zero) continue;
                var corners = part.GetCornersOnGround();
                bodies.Add(new Body(vehicle.id, part.Position, mover.Velocity, mover.TurnRate,
                                    part.Size.Z, corners[3] - corners[0]));
                // Not the queue on the bridge above.
                if (mover.Velocity.LengthSquared() < 0.25f && Vector3.Distance(part.Position, truck) < 120f && MathF.Abs(part.Position.Y - truck.Y) < 5f
                    && tracker.Knows(vehicle.id, now)) still.Add(BoxOf(corners));
            }
        }
        ParkedVehicle[] parkedCars = [];
        try { parkedCars = ParkedVehiclesProvider.Current.GetCurrentParkedVehicleData()?.vehicles?.ToArray() ?? []; } catch { } // the list can change under us
        foreach (var parked in parkedCars)
            if (parked.Position != Vector3.Zero && Vector3.Distance(parked.Position, truck) < 120f && MathF.Abs(parked.Position.Y - truck.Y) < 5f)
                still.Add(BoxOf(parked.GetCornersOnGround()));
        standing = still.ToArray();
        return movers;
    }

    private Crossing? NextCrossing(PlannedPathData planned, List<RoutePoint> route, float front)
    {
        Crossing? next = null;
        junctionPieces = 0;
        misplaced = 0;
        foreach (var item in planned.PlannedPath.ToArray())
        {
            PrefabPath? mine = item.prefabPath;
            PrefabDescriptor? descriptor = mine?.Prefab.Descriptor;
            if (mine == null || descriptor == null || mine.Prefab.Prefab.Nodes.Count < 3) continue;

            junctionPieces++;
            Func<Vector3, Vector3>? toWorld = PrefabGeometry.WorldTransform(mine.Prefab);
            if (toWorld == null) { misplaced++; continue; }

            if (!lanesByPrefab.TryGetValue(mine.Prefab, out var lanes))
            {
                if (lanesByPrefab.Count > 200) lanesByPrefab.Clear();
                lanesByPrefab[mine.Prefab] = lanes = BuildLanes(descriptor, toWorld);
            }

            if (!rings.TryGetValue(mine.Prefab, out Ring? ring))
            {
                if (rings.Count > 200) rings.Clear();
                rings[mine.Prefab] = ring = BuildRing(descriptor, toWorld);
            }
            if (ring != null)
            {
                Crossing? round = Junction.Roundabout(route, ring, front);
                if (round != null && round.Exit >= 0 && (next == null || round.Entry < next.Entry))
                    next = round with { Ring = ring };
                continue;
            }

            var myPoints = mine.Curves.SelectMany(c => PrefabGeometry.Sample(c, toWorld)).ToList();
            int priority = mine.Curves.Count == 0 ? 0 : mine.Curves.Max(c => (int)(byte)c.PriorityModifier);
            bool lights = !liveLights && mine.Curves.Any(c => c.SemaphoreId != -1 && descriptor.Semaphores.Any(s =>
                s.SemaphoreId == c.SemaphoreId && (s.Type.ToString().StartsWith("TrafficLight")
                    // Most lights only name a profile.
                    || s.Type.ToString() == "UseProfile" && Junction.IsLightProfile(s.Profile.ToString()))));

            Crossing? found = Junction.Analyze(route, myPoints, priority, lights, lanes);
            // Skip junctions already behind you.
            if (found == null || found.Exit < 0) continue;
            // A piece with no priority on either road is not a real junction.
            if (found.Verdict == Verdict.Equal && found.Ours == 0 && found.Theirs == 0) continue;
            if (next == null || found.Entry < next.Entry) next = found;
        }
        return next;
    }

    // A junction is a roundabout if some of its lanes lead back into themselves.
    private static Ring? BuildRing(PrefabDescriptor descriptor, Func<Vector3, Vector3> toWorld)
    {
        var loop = new List<Vector3[]>();
        for (int i = 0; i < descriptor.NavCurves.Count; i++)
        {
            var seen = new HashSet<int>();
            var next = new Stack<int>(descriptor.NavCurves[i].NextLines);
            while (next.Count > 0)
            {
                int n = next.Pop();
                if (!seen.Add(n)) continue;
                foreach (int m in descriptor.NavCurves[n].NextLines) next.Push(m);
            }
            if (seen.Contains(i)) loop.Add(PrefabGeometry.Sample(descriptor.NavCurves[i], toWorld).ToArray());
        }
        return Junction.FindRing(loop);
    }

    // Every way through the junction, from each entry to each exit.
    private static List<Lane> BuildLanes(PrefabDescriptor descriptor, Func<Vector3, Vector3> toWorld)
    {
        var lanes = new List<Lane>();
        void Walk(int index, List<NavCurve> chain)
        {
            if (lanes.Count >= 200) return;
            chain.Add(descriptor.NavCurves[index]);
            var next = descriptor.NavCurves[index].NextLines;
            if (next.Count == 0 || chain.Count > 12)
            {
                var points = chain.SelectMany(c => PrefabGeometry.Sample(c, toWorld)).ToArray();
                lanes.Add(new Lane(points, chain.Max(c => (int)(byte)c.PriorityModifier)));
            }
            else
            {
                foreach (var n in next) Walk(n, chain);
            }
            chain.RemoveAt(chain.Count - 1);
        }

        for (int i = 0; i < descriptor.NavCurves.Count; i++)
            if (descriptor.NavCurves[i].PreviousLines.Count == 0)
                Walk(i, new List<NavCurve>());
        return lanes;
    }

    private void Render()
    {
        Line[]? current = panel;
        if (current == null)
        {
            ImGui.Text("Waiting for the game...");
            return;
        }

        foreach (var line in current)
            ImGui.TextColored(line.Color, line.Text);
    }
}
