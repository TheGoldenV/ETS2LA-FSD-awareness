namespace BlindSpotBeeper;

/// <summary>How long a pass takes and how much road it covers.</summary>
public readonly record struct PassPlan(float Seconds, float Metres);

/// <summary>The sums behind passing on the other side of a two-way road. No game types here.</summary>
public static class TwoWayMath
{
    public const float Margin = 3f;         // seconds to spare before anything oncoming arrives
    public const float Sideways = 0.9f;     // m/s, how fast the path moves you across

    /// <summary>
    ///  Gaining `gain` metres on a vehicle doing `theirs`, from `speed` up to `top` at `accel`.
    ///  Null if it cannot be done within 45 s, or not quickly enough to bother.
    /// </summary>
    public static PassPlan? Plan(float gain, float speed, float theirs, float top, float accel)
    {
        if (gain <= 0f) return new PassPlan(0f, 0f);
        if (top - theirs < 3f) return null;
        float v = speed, covered = 0f, gained = 0f;
        for (int step = 1; step <= 450; step++)
        {
            v = MathF.Min(top, v + accel * 0.1f);
            covered += v * 0.1f;
            gained += (v - theirs) * 0.1f;
            if (gained >= gain) return new PassPlan(step * 0.1f, covered);
        }
        return null;
    }

    /// <summary>Seconds to move one lane across and settle.</summary>
    public static float Across(float width) => MathF.Abs(width) / Sideways + 1f;

    /// <summary>Seconds until a vehicle that far off, closing at its speed plus yours, reaches you.</summary>
    public static float Meet(float distance, float mine, float theirs) => distance / MathF.Max(mine + theirs, 1f);

    /// <summary>Road you need to see clear: everything an unseen vehicle at `worst` covers meanwhile, plus you.</summary>
    public static float Needed(float seconds, float metres, float worst) => metres + worst * (seconds + Margin);

    /// <summary>Seconds to drop back behind a vehicle you are beside: brake to below its speed, then fall back.</summary>
    public static float DropBack(float behind, float speed, float theirs, float brake = 2.5f)
    {
        // behind: metres your front still has to fall back to be behind their rear (0 if already).
        float v = speed, lost = 0f;
        for (int step = 1; step <= 300; step++)
        {
            v = MathF.Max(theirs - 4f, v - brake * 0.1f);
            lost += (theirs - v) * 0.1f;
            if (lost >= behind) return step * 0.1f;
        }
        return 30f;
    }

    public static float Toward(float from, float to, float step) =>
        from < to ? MathF.Min(to, from + step) : MathF.Max(to, from - step);

    /// <summary>
    ///  How far across the path is (0 your lane, 1 the other one) at each end of each road piece.
    ///  Pieces are metres along the road, in order. The piece you are on is a straight line through
    ///  where the path is now under you, so changing plan never moves it under the truck; it heads
    ///  for `want` over `look` metres, no steeper than `most` per metre. Pieces further on carry on
    ///  from there. Pieces behind you come back as NaN: leave them be. Whatever is wanted, the
    ///  path is back to 0 by `stop`, so the end of the road piece is never moved.
    /// </summary>
    public static (float Near, float Far)[] Lines(IReadOnlyList<(float Near, float Far)> pieces, float at, float now,
                                                  float want, float look, float most, float stop = float.MaxValue)
    {
        float Cap(float x) => stop == float.MaxValue ? float.MaxValue : MathF.Max(0f, (stop - x) * most);
        var lines = new (float, float)[pieces.Count];
        float slope = Math.Clamp((want - now) / MathF.Max(look, 1f), -most, most);
        float? carry = null;
        for (int i = 0; i < pieces.Count; i++)
        {
            var (near, far) = pieces[i];
            if (carry == null && far < at)
            {
                lines[i] = (float.NaN, float.NaN);
                continue;
            }
            if (carry == null)
            {
                // Under you: exactly through where you are now, or the path would jump.
                float back = now - slope * (at - near);
                float ahead = MathF.Min(now + slope * (far - at), MathF.Max(Cap(far), now - most * (far - at)));
                if (far - at > 0.01f) back = now - (ahead - now) / (far - at) * (at - near);
                lines[i] = (back, ahead);
                carry = ahead;
            }
            else
            {
                float start = carry.Value;
                float end = MathF.Min(Toward(start, want, most * (far - near)), MathF.Max(Cap(far), start - most * (far - near)));
                lines[i] = (start, end);
                carry = end;
            }
        }
        return lines;
    }

    /// <summary>
    ///  How far ahead the game tells us about traffic. Learnt from the distance at which
    ///  vehicles first show up, taking a low one so a lucky long sighting does not count.
    /// </summary>
    public sealed class Horizon
    {
        private readonly Queue<float> firsts = new();
        public const float Most = 1000f; // only a cap: the game decides how far it lists traffic

        public const int Kept = 200;   // what the game shows does not change: learn once, keep it

        public void Add(float distance)
        {
            firsts.Enqueue(distance);
            while (firsts.Count > Kept) firsts.Dequeue();
        }

        /// <summary>The sightings, for saving. Load puts them back after a restart.</summary>
        public float[] Sightings => firsts.ToArray();

        public void Load(IEnumerable<float> saved)
        {
            foreach (var d in saved.Where(d => d > 0f && d <= Most).TakeLast(Kept)) Add(d);
        }

        public int Count => firsts.Count;

        /// <summary>Null until enough vehicles have been seen to tell.</summary>
        public float? Value(float? farthestWhenFull = null)
        {
            if (firsts.Count < 8) return null;
            float low = firsts.OrderBy(d => d).ElementAt(firsts.Count / 5);
            float value = MathF.Min(low, Most);
            return farthestWhenFull is float f ? MathF.Min(value, f) : value;
        }
    }

    /// <summary>Where the path is at `at`, from lines as Lines gave them.</summary>
    public static float At(IReadOnlyList<(float Near, float Far)> pieces, IReadOnlyList<(float Near, float Far)> lines, float at)
    {
        for (int i = 0; i < pieces.Count; i++)
        {
            var (near, far) = pieces[i];
            if (at < near || at > far || float.IsNaN(lines[i].Near)) continue;
            float t = far - near < 0.01f ? 0f : (at - near) / (far - near);
            return lines[i].Near + (lines[i].Far - lines[i].Near) * t;
        }
        return 0f;
    }
}
