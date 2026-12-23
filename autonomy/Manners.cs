using System.Numerics;

namespace Autonomy;

/// <summary>One traffic light as the game reports it.</summary>
/// <param name="Axis">Level direction of its own Z axis: along the road it is for, whichever way round.</param>
public readonly record struct LightSeen(int Id, Vector3 At, Vector2 Axis, LightPhase Phase, float Left);

/// <summary>
///  Which of the lights around is yours. The game does not say, and slowing down for the crossing road's light would be worse
///  than doing nothing: so it watches which ones you drive through on green first, and only speaks after three it had right.
/// </summary>
public sealed class LightPicker
{
    public const int Needed = 3;
    private readonly int[] votes = new int[2];          // its Z axis along your road, or its X axis
    private readonly LightSeen?[] last = new LightSeen?[2];
    private readonly HashSet<int> counted = new();

    public bool Sure => Math.Max(votes[0], votes[1]) >= Needed;

    private static LightSeen? Pick(IReadOnlyList<LightSeen> all, Vector3 front, Vector2 forward, int axis, float reach)
    {
        var right = new Vector2(-forward.Y, forward.X);
        LightSeen? best = null;
        float nearest = reach;
        foreach (var l in all)
        {
            Vector2 d = new(l.At.X - front.X, l.At.Z - front.Z), a = axis == 0 ? l.Axis : new(-l.Axis.Y, l.Axis.X);
            float ahead = Vector2.Dot(d, forward), side = Vector2.Dot(d, right);
            if (MathF.Abs(l.At.Y - front.Y) > 9f || ahead < 0f || ahead >= nearest || MathF.Abs(side) > 5f + ahead * 0.12f || MathF.Abs(side) > 14f) continue;
            if (MathF.Abs(Vector2.Dot(a, forward)) < 0.85f) continue;
            (best, nearest) = (l, ahead);
        }
        return best;
    }

    /// <summary>Your light ahead and the metres to it, or null while there is none or it is not sure.</summary>
    public (LightSeen Light, float Ahead)? Step(IReadOnlyList<LightSeen> all, Vector3 front, Vector2 forward, float speed, float reach = 250f)
    {
        for (int axis = 0; axis < 2; axis++)
        {
            var now = Pick(all, front, forward, axis, reach);
            // The one it had chosen has just been driven through: was it green?
            if (last[axis] is { } was && now?.Id != was.Id && speed > 5f && Vector2.Dot(new Vector2(was.At.X - front.X, was.At.Z - front.Z), forward) < 1f
                && all.FirstOrDefault(l => l.Id == was.Id) is { At: var at } seen && at != Vector3.Zero && counted.Add(was.Id * 2 + axis))
                votes[axis] = Math.Clamp(votes[axis] + (seen.Phase is LightPhase.Green or LightPhase.AmberToRed ? 1 : seen.Phase == LightPhase.Red ? -2 : 0), -3, 6);
            last[axis] = now;
        }
        if (counted.Count > 400) counted.Clear();
        int best = votes[0] >= votes[1] ? 0 : 1;
        if (!Sure || last[best] is not { } mine) return null;
        return (mine, Vector2.Dot(new Vector2(mine.At.X - front.X, mine.At.Z - front.Z), forward));
    }
}
