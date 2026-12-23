using System.Numerics;
using System.Text.RegularExpressions;

namespace Autonomy;

/// <summary>What the truck pulls. All zero: driving without a trailer.</summary>
/// <param name="Trailer">Mass of the empty trailer(s), kg.</param>
/// <param name="Cargo">Mass of the load, kg.</param>
/// <param name="Height">Height of the load's centre above the road (m), null when not known.</param>
/// <param name="Name">The cargo's name or id: tanks and hanging loads move about.</param>
public readonly record struct Load(float Trailer, float Cargo, float? Height = null, string Name = "");

/// <summary>What it found on the way ahead.</summary>
/// <param name="Now">m/s: the fastest it may go now so that gentle braking makes every bend ahead. Large when nothing bends.</param>
/// <param name="Speeds">The same for every 2.5 m of the line from its start (after the points ahead of it are taken into account).</param>
/// <param name="Bend">Metres to the bend that decides Now, and the speed for it; null when there is none.</param>
public sealed record TipPlan(float Now, float[] Speeds, (float At, float Speed)? Bend, string Reason);

/// <summary>
///  How fast a bend can be driven before the load tips the trailer over. A truck on its own is wild long before it tips:
///  the owner's went through bends at 5 to 6 m/s² without trouble, so there it asks for next to nothing and leaves the rest
///  to BendSpeed. A high or a liquid load tips at much less, and gives no warning.
/// </summary>
public static class TipOver
{
    /// <summary>Sideways m/s² for a truck without a load.</summary>
    public const float Alone = 5.5f;
    private const float Gravity = 9.81f;
    private const float HalfTrack = 0.95f;      // metres from the middle to where the outer tyres carry
    private const float Flex = 0.85f;           // tyres and springs lean out before the wheels lift
    private const float Margin = 0.7f;          // part of the tipping point that is used
    private const float EmptyHeight = 1.1f, UsualHeight = 1.95f;   // centre of an empty trailer, of a load we know nothing about
    private const float Swinging = 0.8f;        // a liquid or hanging load moves outwards by itself

    private static readonly Regex moving = new(
        @"\b(milk|water|juice|wine|diesel|petrol|gasoline|kerosene|fuel|lpg|lng|propane|ethanol|methanol|ammonia|chlorine|acid|hypochlorite|glycol|solvents?|liquid|tank(er)?|livestock|cattle|pigs|sheep|carcass(es)?)\b|_oil\b|\boil\b",
        RegexOptions.IgnoreCase | RegexOptions.Compiled);

    /// <summary>Does this load slosh or swing? Judged by its name or id ("sulfuric_acid", "Diesel", "Livestock").</summary>
    public static bool Moves(string? cargo) => cargo is { Length: > 0 } && moving.IsMatch(cargo.Replace('_', ' '));

    /// <summary>Sideways m/s² at which the inner wheels leave the road.</summary>
    public static float Tips(in Load load)
    {
        float mass = load.Trailer + load.Cargo;
        if (mass < 500f) return Gravity * HalfTrack / 1.0f * Flex;
        float height = (load.Trailer * EmptyHeight + load.Cargo * (load.Height ?? UsualHeight)) / mass;
        // Mostly full of something that moves counts in full; a nearly empty tank has little to swing.
        float swing = Moves(load.Name) ? 1f - (1f - Swinging) * Math.Clamp(load.Cargo / 8000f, 0f, 1f) : 1f;
        return Gravity * HalfTrack / MathF.Max(height, 0.5f) * Flex * swing;
    }

    /// <summary>Sideways m/s² it plans with.</summary>
    public static float Safe(in Load load) => MathF.Min(Alone, Tips(load) * Margin);

    /// <param name="line">The way ahead from the bumper, in order.</param>
    /// <param name="decel">How hard it is willing to slow down for a bend (m/s²).</param>
    public static TipPlan Plan(IReadOnlyList<Vector2> line, in Load load, float speed, float decel = 2f)
    {
        const float step = 2.5f;
        var p = Even(line, step);
        var speeds = new float[p.Count];
        float safe = Safe(load);
        for (int i = 0; i < p.Count; i++) speeds[i] = MathF.Min(999f, MathF.Sqrt(safe / MathF.Max(Curvature(p, i), 1e-5f)));

        // Backwards: each point as fast as the next one allows with gentle braking.
        (float At, float Speed)? bend = null;
        int decides = -1;
        for (int i = p.Count - 2; i >= 0; i--)
        {
            float reach = MathF.Sqrt(speeds[i + 1] * speeds[i + 1] + 2f * decel * step);
            if (reach < speeds[i]) speeds[i] = reach;
            else decides = i;
        }
        float now = p.Count > 0 ? speeds[0] : 999f;
        if (decides >= 0 && speeds[decides] < 60f) bend = (decides * step, speeds[decides]);
        string reason = now < speed - 0.5f && bend is { } b
            ? $"bend in {b.At:F0} m: {b.Speed * 3.6f:F0} km/h" + (Moves(load.Name) ? " with a load that moves" : safe < Alone - 0.1f ? " with this load" : "")
            : "";
        return new(now, speeds, bend, reason);
    }

    // 1/m around point i. Turned over 40 m, twice in a row the same way: a sideways jump in the line (a lane change) turns
    // back at once and is no bend. Corners of a street are shorter than that and turn so far that they cannot be a jump.
    private static float Curvature(List<Vector2> p, int i)
    {
        float Turn(int from, int span)
        {
            int to = from + span;
            return from < 0 || to + 2 >= p.Count ? 0f : Angle(p[from + 2] - p[from], p[to + 2] - p[to]);
        }
        const float step = 2.5f;
        float a = Turn(i - 8, 16), b = Turn(i - 4, 16), wide = a * b <= 0f ? 0f : MathF.Min(MathF.Abs(a), MathF.Abs(b)) / (16 * step);
        float near = MathF.Abs(Turn(i - 3, 6)), corner = near > 0.45f && MathF.Abs(Turn(i - 6, 12)) > 0.6f ? near / (6 * step) : 0f;
        float bend = MathF.Max(wide, corner);
        return bend < 0.002f ? 0f : bend;
    }

    private static float Angle(Vector2 a, Vector2 b) => MathF.Atan2(a.X * b.Y - a.Y * b.X, Vector2.Dot(a, b));

    private static List<Vector2> Even(IReadOnlyList<Vector2> line, float step)
    {
        var r = new List<Vector2>();
        if (line.Count == 0) return r;
        r.Add(line[0]);
        float left = step;
        for (int i = 0; i + 1 < line.Count; i++)
        {
            Vector2 a = line[i], d = line[i + 1] - a;
            float len = d.Length(), at = left;
            if (len < 1e-4f) continue;
            for (; at <= len; at += step) r.Add(a + d / len * at);
            left = at - len;
        }
        return r;
    }
}
