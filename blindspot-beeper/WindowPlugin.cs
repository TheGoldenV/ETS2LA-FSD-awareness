using System.Numerics;

using ETS2LA.Backend.Events;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Overlay;
using ETS2LA.Shared;

using Hexa.NET.ImGui;

namespace BlindSpotBeeper;

/// <summary>A small top-down view of your rig, the traffic around it and both blind spots.</summary>
public class BlindSpotWindowPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.blindspotwindow",
        Name = "Blind Spot Window",
        Description = "Overlay map of your rig and the traffic around it. Red: in a blind spot or about to hit you. Orange: closing in. Shows the merge gap.",
        Version = "0.6.0",
        AuthorName = "TheGoldenV"
    };

    public override float TickRate => 30f;

    private const float ViewHalfWidth = 30f;  // metres either side
    private const float ViewAhead = 70f;      // metres ahead of the cab
    private const float ViewBehind = 30f;     // metres behind the last trailer
    private const float RigWidth = 2.5f;

    private static readonly Vector4 RigColor = new(0.35f, 0.65f, 1f, 1f);
    private static readonly Vector4 CarColor = new(0.7f, 0.7f, 0.7f, 1f);
    private static readonly Vector4 DangerCar = new(1f, 0.25f, 0.2f, 1f);
    private static readonly Vector4 ZoneBlocked = new(1f, 0.2f, 0.2f, 0.45f);
    private static readonly Vector4 ZoneSignal = new(0.2f, 0.9f, 0.4f, 0.35f);
    private static readonly Vector4 ZoneIdle = new(0.6f, 0.6f, 0.6f, 0.12f);
    private static readonly Vector4 ClosingCar = new(1f, 0.65f, 0.15f, 1f);
    private static readonly Vector4 GapWaiting = new(1f, 0.7f, 0.15f, 0.4f);
    private static readonly Vector4 GapOpen = new(0.2f, 0.9f, 0.4f, 0.5f);

    // Vehicle ids Cross Traffic Assist is warning about, and when it last said so.
    private volatile int[] threats = Array.Empty<int>();
    private long threatsAt;
    // Lane lines around you and the lane you are in, also from Cross Traffic Assist.
    private volatile Vector3[][] roads = Array.Empty<Vector3[]>();
    private volatile Vector3[] myLane = Array.Empty<Vector3>();
    private long roadsAt;
    // The space to pull into when overtaking, what to say about it, and how bad it is.
    private (Vector3[] Slot, string Text, int Level) overtake = (Array.Empty<Vector3>(), "", 0);
    private long overtakeAt;
    private readonly object overtakeLock = new();
    private static readonly Vector4 LaneEdge = new(0.8f, 0.8f, 0.8f, 0.3f);
    private static readonly Vector4 MyLaneColor = new(0.3f, 0.7f, 1f, 0.55f);
    private readonly Dictionary<int, (float Distance, long Time, bool Closing)> seen = new();

    // Points are (metres right, metres forward) from the truck.
    private sealed record Shape(Vector2[] Points, Vector4 Color);
    private sealed record Stroke(Vector2 From, Vector2 To, Vector4 Color, float Metres);
    private sealed record View(List<Shape> Shapes, List<Stroke> Strokes, float Top, float Bottom, string Status, string Overtake, Vector4 OvertakeColor);
    private volatile View? view;

    private readonly WindowDefinition window = new()
    {
        Title = "Blind Spot",
        Width = 300,
        Height = 470,
        X = 40,
        Y = 220,
        Alpha = 0.85f,
    };

    public override void OnEnable()
    {
        GameTelemetry.Current.ReadTrailerData = true;
        OverlayHandler.Current.RegisterWindow(window, Render);
        Events.Current.Subscribe<int[]>("CrossTraffic.Threats", OnThreats);
        Events.Current.Subscribe<Vector3[][]>("CrossTraffic.RoadLines", OnRoads);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.MyLane", OnMyLane);
        Events.Current.Subscribe<(Vector3[], string, int)>("CrossTraffic.Overtake", OnOvertake);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Events.Current.Unsubscribe<int[]>("CrossTraffic.Threats", OnThreats);
        Events.Current.Unsubscribe<Vector3[][]>("CrossTraffic.RoadLines", OnRoads);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.MyLane", OnMyLane);
        Events.Current.Unsubscribe<(Vector3[], string, int)>("CrossTraffic.Overtake", OnOvertake);
        OverlayHandler.Current.UnregisterWindow(window);
        view = null;
    }

    private void OnRoads(Vector3[][] lines)
    {
        roads = lines;
        Interlocked.Exchange(ref roadsAt, Environment.TickCount64);
    }

    private void OnMyLane(Vector3[] points) => myLane = points;

    private void OnOvertake((Vector3[], string, int) said)
    {
        lock (overtakeLock) overtake = said;
        Interlocked.Exchange(ref overtakeAt, Environment.TickCount64);
    }

    private void OnThreats(int[] ids)
    {
        threats = ids;
        Interlocked.Exchange(ref threatsAt, Environment.TickCount64);
    }

    private long zoomUntil;

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive) { view = null; return; }
        if (data.paused) return;

        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) { view = null; return; }

        Unit truck = rig[0];
        float speed = Rig.Speed(data);
        int blinker = Rig.Blinker(data);
        if (blinker == 0) blinker = Rig.HeldSide;

        var shapes = new List<Shape>();
        Vector2 Local(Vector3 world)
        {
            var (along, side) = truck.ToLocal(world);
            return new Vector2(side, along);
        }

        bool left = Rig.Occupied(rig, speed, -1);
        bool right = Rig.Occupied(rig, speed, 1);
        foreach (int side in new[] { -1, 1 })
        {
            bool blocked = side < 0 ? left : right;
            Vector4 color = blocked ? ZoneBlocked : blinker == side ? ZoneSignal : ZoneIdle;
            foreach (var quad in Geometry.Zones(rig, side))
                shapes.Add(new Shape(quad.Select(Local).ToArray(), color));
        }

        foreach (var unit in rig)
        {
            float angle = unit.Heading * MathF.Tau;
            var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
            var across = new Vector3(MathF.Cos(angle), 0, -MathF.Sin(angle)) * (RigWidth / 2);
            Vector3 front = unit.Origin + forward * unit.Front;
            Vector3 rear = unit.Origin + forward * unit.Rear;
            shapes.Add(new Shape(new[]
            {
                Local(front - across), Local(front + across), Local(rear + across), Local(rear - across)
            }, RigColor));
        }

        // The gap the merge helper is aiming for.
        if ((Rig.Gap ?? Rig.PassGap) is { } gap)
        {
            float near = gap.Side * 3f, far = gap.Side * 6f, half = gap.Length / 2;
            shapes.Add(new Shape(new[]
            {
                new Vector2(near, gap.Middle + half), new Vector2(far, gap.Middle + half),
                new Vector2(far, gap.Middle - half), new Vector2(near, gap.Middle - half)
            }, gap.Open ? GapOpen : GapWaiting));
        }

        AddTraffic(shapes, rig, speed, Local);

        float length = Geometry.RigLength(rig);
        string status = Rig.CutIn != 0 ? $"TRAILER CUTTING IN: {(Rig.CutIn < 0 ? "left" : "right")}"
                      : left && right ? "Both sides blocked"
                      : left ? "Left blocked"
                      : right ? "Right blocked"
                      : "Both sides clear";
        var (slot, said, level) = (Array.Empty<Vector3>(), "", 0);
        if (Environment.TickCount64 - Interlocked.Read(ref overtakeAt) < 1000)
            lock (overtakeLock) (slot, said, level) = overtake;

        // Look further up the road while there is someone to pass.
        if (slot.Length > 0) zoomUntil = Environment.TickCount64 + 8000;
        if (speed < 20f / 3.6f) zoomUntil = 0;
        float top = truck.Front + (Environment.TickCount64 < zoomUntil ? ViewAhead * 2 : ViewAhead),
              bottom = truck.Front - length - ViewBehind;
        var strokes = RoadStrokes(truck, top, bottom, Local);
        for (int i = 1; i < slot.Length; i++)
            strokes.Add(new Stroke(Local(slot[i - 1]), Local(slot[i]), level == 2 ? ZoneBlocked : GapOpen, 3.5f));
        view = new View(shapes, strokes, top, bottom, status, said,
                        level == 2 ? DangerCar : level == 1 ? ZoneSignal with { W = 1f } : CarColor);
    }

    private List<Stroke> RoadStrokes(Unit truck, float top, float bottom, Func<Vector3, Vector2> local)
    {
        var strokes = new List<Stroke>();
        if (Environment.TickCount64 - Interlocked.Read(ref roadsAt) > 1000) return strokes;

        void Add(Vector3[] line, Vector4 color, float metres)
        {
            for (int i = 1; i < line.Length; i++)
            {
                if (MathF.Abs(line[i].Y - truck.Origin.Y) > 4f) continue; // bridges and underpasses
                Vector2 a = local(line[i - 1]), b = local(line[i]);
                if (MathF.Min(MathF.Abs(a.X), MathF.Abs(b.X)) > ViewHalfWidth) continue;
                if (MathF.Max(a.Y, b.Y) < bottom || MathF.Min(a.Y, b.Y) > top) continue;
                strokes.Add(new Stroke(a, b, color, metres));
            }
        }
        Add(myLane, MyLaneColor, 1.5f);
        foreach (var line in roads) Add(line, LaneEdge, 0.25f);
        return strokes;
    }

    private void AddTraffic(List<Shape> shapes, List<Unit> rig, float speed, Func<Vector3, Vector2> local)
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return;

        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero) continue;
            if (Vector3.Distance(vehicle.Position, rig[0].Origin) > 180f) continue;

            float behind = Geometry.BehindReach(vehicle.speed, speed);
            bool threat = Environment.TickCount64 - Interlocked.Read(ref threatsAt) < 500 && threats.Contains(vehicle.id);
            bool oncoming = Rig.Oncoming(vehicle.id, rig[0]);
            // Orange is only for traffic going your way, in your lane or the next one.
            bool closing = Closing(vehicle.id, Vector3.Distance(vehicle.Position, rig[0].Origin))
                           && !oncoming && MathF.Abs(rig[0].ToLocal(vehicle.Position).Side) < 7f;
            foreach (var part in vehicle.trailers.Cast<BaseVehicle>().Prepend(vehicle))
            {
                if (part.Position == Vector3.Zero) continue;
                if (MathF.Abs(part.Position.Y - rig[0].Origin.Y) > Geometry.MaxHeightMetres) continue;

                bool danger = !oncoming && ((Geometry.InBlindSpot(rig, part.Position, part.Size.Z, -1, behind)
                                          || Geometry.InBlindSpot(rig, part.Position, part.Size.Z, 1, behind))
                                         && !Rig.Following(rig, vehicle.id, vehicle)
                                         || Rig.ComingUp(rig, speed, vehicle, -1) || Rig.ComingUp(rig, speed, vehicle, 1));
                shapes.Add(new Shape(part.GetCornersOnGround().Select(local).ToArray(),
                                     danger || threat ? DangerCar : closing ? ClosingCar : CarColor));
            }
        }
    }

    // Coming towards you: the distance shrinks by more than 4 m a second.
    private bool Closing(int id, float distance)
    {
        long now = Environment.TickCount64;
        if (!seen.TryGetValue(id, out var last) || now - last.Time > 1000)
        {
            seen[id] = (distance, now, false);
            return false;
        }
        if (now - last.Time < 300) return last.Closing;
        bool closing = (last.Distance - distance) * 1000f / (now - last.Time) > 4f;
        seen[id] = (distance, now, closing);
        return closing;
    }

    // Runs on the overlay thread, only draws the last snapshot.
    private void Render()
    {
        View? current = view;
        if (current == null)
        {
            ImGui.Text("Waiting for the game...");
            return;
        }

        ImGui.Text(current.Status);
        if (current.Overtake.Length > 0) ImGui.TextColored(current.OvertakeColor, current.Overtake);
        if (Rig.MergeStatus.Length > 0) ImGui.Text(Rig.MergeStatus);
        if (ExitCoach.Line.Length > 0) ImGui.Text(ExitCoach.Line);
        if (Rig.PushLine.Length > 0) ImGui.Text(Rig.PushLine);
        if (Rig.GuardLine.Length > 0) ImGui.Text(Rig.GuardLine);
        if (Rig.WrongLine.Length > 0) ImGui.Text(Rig.WrongLine);
        if (Rig.DesireLine.Length > 0) ImGui.Text(Rig.DesireLine);
        if (Rig.ShoulderLine.Length > 0) ImGui.Text(Rig.ShoulderLine);

        Vector2 origin = ImGui.GetCursorScreenPos();
        Vector2 size = ImGui.GetContentRegionAvail();
        float scale = Math.Min(size.X / (ViewHalfWidth * 2), size.Y / (current.Top - current.Bottom));
        if (scale <= 0) return;

        Vector2 Screen(Vector2 p) => new(origin.X + size.X / 2 + p.X * scale,
                                         origin.Y + (current.Top - p.Y) * scale);

        var draw = ImGui.GetWindowDrawList();
        draw.PushClipRect(origin, origin + size, true);
        foreach (var s in current.Strokes) // the road goes underneath
            draw.AddLine(Screen(s.From), Screen(s.To), ImGui.GetColorU32(s.Color), MathF.Max(s.Metres * scale, 1f));
        foreach (var shape in current.Shapes)
        {
            Vector2[] p = shape.Points;
            draw.AddQuadFilled(Screen(p[0]), Screen(p[1]), Screen(p[2]), Screen(p[3]),
                               ImGui.GetColorU32(shape.Color));
        }
        draw.PopClipRect();
    }
}
