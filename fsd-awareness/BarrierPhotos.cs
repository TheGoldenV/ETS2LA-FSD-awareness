using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text.Json;
using BlindSpotBeeper;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Shared;

namespace FsdAwareness;

/// <summary>
///  Takes pictures of the game as you come up to a barrier, with what the game knows about the
///  barriers (distance, state, angle). To learn what a toll booth, a border or a yard gate looks
///  like, so that they can be told apart later. Only the game's window, and only while it is the
///  window in front. The pictures stay on this PC.
/// </summary>
public class BarrierPhotosPlugin : Feature
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.barrierphotos",
        Name = "Barrier photos",
        Description = "Takes a small picture of the game window as you approach a barrier (toll, border, gate), a few per barrier, " +
                      "with the barrier data beside it, in the CrossTrafficEvents\\barrier-photos folder. For telling barrier types apart.",
        Version = "1.0.0",
        AuthorName = "TheGoldenV",
    };

    public override float TickRate => 2f;

    private const float Range = 110f;        // m: photos start this far from a barrier
    private const double Every = 3.0;        // s between photos
    private const int PerBarrier = 8, Keep = 400;
    private static readonly string Folder = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "CrossTrafficEvents", "barrier-photos");

    private readonly Stopwatch clock = Stopwatch.StartNew();
    private double lastShot = -100, lastNear = -100;
    private int shots;
    private bool stoppedShot;

    [DllImport("user32.dll")] private static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] private static extern bool GetClientRect(IntPtr h, out Rect r);
    [DllImport("user32.dll")] private static extern bool ClientToScreen(IntPtr h, ref Pt p);
    [StructLayout(LayoutKind.Sequential)] private struct Rect { public int L, T, R, B; }
    [StructLayout(LayoutKind.Sequential)] private struct Pt { public int X, Y; }

    public override void Tick()
    {
        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (!data.sdkActive || data.paused) return;
        List<Unit> rig = Rig.Read(data);
        if (rig.Count == 0) return;
        Unit truck = rig[0];
        double now = clock.Elapsed.TotalSeconds;

        var gates = new List<(float Ahead, float Right, int State, float Arm)>();
        var lights = new List<(float Ahead, float Right, int State)>(); // the lane lights above booths, if the game lists them
        foreach (var s in SemaphoreProvider.Current.GetCurrentData()?.semaphores ?? Array.Empty<ETS2LA.Game.SDK.Semaphore>())
        {
            if (s.position == Vector3.Zero) continue;
            Vector3 at = s.GetWorldCoordinates();
            var (ahead, right) = truck.ToLocal(at);
            if (s.type == SemaphoreType.TRAFFICLIGHT)
            {
                if (MathF.Abs(at.Y - truck.Origin.Y) < 12f && ahead is > -5f and < Range && MathF.Abs(right) < 25f) lights.Add((ahead, right, s.state));
                continue;
            }
            if (s.type != SemaphoreType.GATE) continue;
            if (MathF.Abs(at.Y - truck.Origin.Y) > 8f || ahead < -5f || ahead > Range || MathF.Abs(right) > 25f) continue;
            Vector3 x = Vector3.Transform(Vector3.UnitX, s.rotation);
            float tr = truck.Heading * MathF.Tau;
            var rightDir = new Vector2(MathF.Cos(tr), -MathF.Sin(tr));
            float arm = MathF.Atan2(x.X * rightDir.Y - x.Z * rightDir.X, x.X * rightDir.X + x.Z * rightDir.Y) * 180f / MathF.PI;
            gates.Add((ahead, right, s.state, arm));
        }
        if (gates.Count == 0)
        {
            if (now - lastNear > 20) { shots = 0; stoppedShot = false; } // a new barrier next time
            return;
        }
        lastNear = now;

        float nearest = gates.Min(g => g.Ahead);
        float speed = Rig.Speed(data);
        bool stopped = speed < 0.5f && nearest < 10f && !stoppedShot;
        if (!stopped && (shots >= PerBarrier || now - lastShot < Every)) return;
        if (!Shoot(out string? file, out string? why)) { if (why != null && shots == 0) lastShot = now; return; }
        lastShot = now;
        shots++;
        if (stopped) stoppedShot = true;
        try
        {
            File.AppendAllText(Path.Combine(Folder, "index.jsonl"), JsonSerializer.Serialize(new
            {
                file,
                time = DateTime.Now.ToString("HH:mm:ss.f"),
                nearest = MathF.Round(nearest, 1),
                speedKmh = MathF.Round(speed * 3.6f),
                stopped,
                lights = lights.OrderBy(l => l.Ahead).Take(12).Select(l => new { ahead = MathF.Round(l.Ahead, 1), right = MathF.Round(l.Right, 1), state = l.State }),
                gates = gates.OrderBy(g => g.Ahead).Take(12).Select(g => new { ahead = MathF.Round(g.Ahead, 1), right = MathF.Round(g.Right, 1), state = g.State, arm = MathF.Round(g.Arm) }),
            }) + Environment.NewLine);
        }
        catch { }
        Rig.Report($"Barrier photo: {file}, barrier {nearest:F0} m ahead, {speed * 3.6f:F0} km/h");
    }

    /// <summary>The game's window as a small picture, only while it is the window in front.</summary>
    private static bool Shoot(out string? file, out string? why)
    {
        file = why = null;
        try
        {
            IntPtr game = Process.GetProcessesByName("eurotrucks2").FirstOrDefault()?.MainWindowHandle ?? IntPtr.Zero;
            if (game == IntPtr.Zero || GetForegroundWindow() != game) { why = "game not in front"; return false; }
            if (!GetClientRect(game, out Rect r) || r.R - r.L < 320) return false;
            var origin = new Pt { X = 0, Y = 0 };
            ClientToScreen(game, ref origin);
            int w = r.R - r.L, h = r.B - r.T;
            using var full = new Bitmap(w, h);
            using (var g = Graphics.FromImage(full)) g.CopyFromScreen(origin.X, origin.Y, 0, 0, new Size(w, h));
            int tw = Math.Min(w, 1280), th = h * tw / w;
            using var small = new Bitmap(full, new Size(tw, th));

            Directory.CreateDirectory(Folder);
            file = $"{DateTime.Now:yyyyMMdd-HHmmss-fff}.jpg";
            var jpeg = ImageCodecInfo.GetImageEncoders().First(e => e.MimeType == "image/jpeg");
            using var q = new EncoderParameters(1);
            q.Param[0] = new EncoderParameter(Encoder.Quality, 72L);
            small.Save(Path.Combine(Folder, file), jpeg, q);

            var old = new DirectoryInfo(Folder).GetFiles("*.jpg").OrderByDescending(f => f.Name).Skip(Keep);
            foreach (var f in old) f.Delete();
            return true;
        }
        catch (Exception e) { why = e.Message; file = null; return false; }
    }
}
