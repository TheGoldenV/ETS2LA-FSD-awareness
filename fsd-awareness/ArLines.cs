using System.Numerics;
using ETS2LA.Backend.Events;
using ETS2LA.Overlay;
using ETS2LA.Overlay.AR;
using ETS2LA.Shared;

namespace FsdAwareness;

/// <summary>
///  Draws on the road, in 3D: ETS2LA's route (blue), the map lane we follow (green) and the toll
///  guide's line through the booth (yellow; orange while it steers). The game's own camera is
///  used, so the lines stay on the road from any camera (1 to 8, free camera too).
/// </summary>
public class ArLinesPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.arlines",
        Name = "AR lines (route, lane, toll guide)",
        Description = "Draws the route (blue), the map lane (green) and the toll guide (yellow, orange while steering) on the road. " +
                      "Works from any camera. Needs Cross traffic on. The plain look: only used while AR drive view is off.",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
    };

    public override float TickRate => 2f;

    private const string Name = "FsdAwarenessLines";
    private const uint RouteColor = 0x3C8CFFFF, GpsColor = 0xE040FF90, LaneColor = 0x40E060C0, GuideColor = 0xFFD020FF, SteeringColor = 0xFF7A00FF;
    private volatile Vector3[] route = Array.Empty<Vector3>(), lane = Array.Empty<Vector3>(), gps = Array.Empty<Vector3>(), guide = Array.Empty<Vector3>();
    private volatile bool steering, registered;

    public override void OnEnable()
    {
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.Route", OnRoute);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.MyLane", OnLane);
        Events.Current.Subscribe<Vector3[]>("CrossTraffic.Gps", OnGps);
        Events.Current.Subscribe<(Vector3[], bool)>("CrossTraffic.Guide", OnGuide);
        base.OnEnable();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.Route", OnRoute);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.MyLane", OnLane);
        Events.Current.Unsubscribe<Vector3[]>("CrossTraffic.Gps", OnGps);
        Events.Current.Unsubscribe<(Vector3[], bool)>("CrossTraffic.Guide", OnGuide);
        if (registered) OverlayHandler.Current.AR?.UnregisterRenderCallback(Name);
        registered = false;
        route = lane = gps = guide = Array.Empty<Vector3>();
    }

    // The AR layer may come up after us.
    public override void Tick()
    {
        if (registered || OverlayHandler.Current.AR == null) return;
        OverlayHandler.Current.AR.RegisterRenderCallback(new ARRenderCallback
        {
            Definition = new ARRendererDefinition { Name = Name },
            Render3D = Draw,
        });
        registered = true;
    }

    private void OnRoute(Vector3[] points) => route = points;
    private void OnLane(Vector3[] points) => lane = points;
    private void OnGps(Vector3[] points) => gps = points;
    private void OnGuide((Vector3[] Line, bool Steering) g) => (guide, steering) = (g.Line, g.Steering);

    private void Draw()
    {
        var ar = OverlayHandler.Current.AR;
        if (ar == null) return;
        Polyline(ar, gps, GpsColor, 2f, 0.05f); // the game's GPS route (purple), node to node: corners cut
        Polyline(ar, route, RouteColor, 4f, 0.15f);
        Polyline(ar, lane, LaneColor, 3f, 0.1f);
        var g = guide;
        if (g.Length == 2)
        {
            ar.Draw3DLine(g[0], g[1], steering ? SteeringColor : GuideColor, 6f);
            // The booth opening: a mark 60 m along the line, where the barrier is.
            Vector3 gate = g[0] + (g[1] - g[0]) * (60f / 80f);
            ar.Draw3DCircle(gate, 1.2f, steering ? SteeringColor : GuideColor, false, 4f);
        }
    }

    private static void Polyline(ARRenderer ar, Vector3[] points, uint color, float thickness, float lift)
    {
        var up = new Vector3(0, lift, 0);
        for (int i = 0; i + 1 < points.Length && i < 300; i++)
            ar.Draw3DLine(points[i] + up, points[i + 1] + up, color, thickness);
    }
}
