using System.Numerics;

namespace CrossTraffic;

/// <summary>Notices a hit from new damage, or from losing speed faster than any brakes can.</summary>
public sealed class Impact
{
    private const double Step = 0.25;
    private const float Damage = 0.001f;    // 0.1 %; driving alone wears far slower than this
    // m/s². Measured 12-21 Dec: this truck brakes at 10 with half the pedal and up to 16 (once 23) with all of it, so 14
    // alone called 10 hard stops a crash. The real ones were 17 to 78 with the brake off or half on.
    private const float Brutal = 14f, PerBrake = 14f;

    private (double T, float Damage, int Trailers, float Speed, Vector3 At)? last;
    private (double T, float Brake) pressed = (-9, 0f);   // hardest brake of the last second

    /// <param name="moved">You were put somewhere else, so what came before is unrelated.</param>
    public string? Check(double t, float damage, int trailers, float speed, Vector3 at, out bool moved, float brake = 0f)
    {
        moved = false;
        if (brake >= pressed.Brake || t - pressed.T > 1) pressed = (t, brake);
        if (last is { } early && t - early.T < Step) return null;
        var before = last;
        last = (t, damage, trailers, speed, at);
        if (before is not { } was || t - was.T > 1) return null;

        if (Vector3.Distance(at, was.At) > 60f)
        {
            moved = true;
            return null;
        }
        float added = damage - was.Damage;
        // Coupling a damaged trailer is not a crash.
        if (trailers == was.Trailers && added > Damage) return $"crash: new damage, {added * 100:F1} %";
        if ((MathF.Abs(was.Speed) - MathF.Abs(speed)) / (float)(t - was.T) > Brutal + PerBrake * Math.Clamp(pressed.Brake, 0f, 1f))
            return $"crash: {MathF.Abs(was.Speed) * 3.6f:F0} to {MathF.Abs(speed) * 3.6f:F0} km/h at once";
        return null;
    }

    public void Reset() => last = null;
}
