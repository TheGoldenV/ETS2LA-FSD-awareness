using System.Numerics;
using System.Text.RegularExpressions;

namespace CrossTraffic;

public enum SignKind { None, Priority, GiveWay, Stop }

/// <summary>A road sign standing in the map. Facing is the direction its node points.</summary>
public readonly record struct RoadSign(SignKind Kind, Vector3 Position, Vector3 Facing);

public static class Signs
{
    private const float Before = 60f;   // how far ahead of the junction a sign can stand
    private const float After = 6f;
    private const float Verge = 14f;    // how far to your right
    private const float MaxHeight = 5f;

    /// <summary>What a sign model means, from its file name, for example "give_road_ro".</summary>
    public static SignKind Classify(string model)
    {
        if (model.Contains("give_road") && !model.StartsWith("pedestrians")) return SignKind.GiveWay;
        if (Regex.IsMatch(model, "^(?!no_)([a-z]{2}_)?stop(_([a-z]{2,3}|swe|dwarf_[a-z]{2}))?$")) return SignKind.Stop;
        if (model.Contains("main_road") && !model.Contains("end") && !model.Contains("roundabout"))
            return SignKind.Priority;
        return SignKind.None;
    }

    /// <summary>Sign tokens used by the map, read from the text of a sign definition file.</summary>
    public static IEnumerable<(string Token, SignKind Kind)> Parse(string definitions)
    {
        foreach (Match m in Regex.Matches(definitions, @"sign_model\s*:\s*sign\.(\w+)\s*\{([^}]*)\}"))
        {
            Match file = Regex.Match(m.Groups[2].Value, @"model_desc:\s*""[^""]*/traffic/[^""]*?([^/""]+)\.pmd""");
            if (!file.Success) continue;
            SignKind kind = Classify(file.Groups[1].Value);
            if (kind != SignKind.None) yield return (m.Groups[1].Value, kind);
        }
    }

    /// <summary>
    ///  The sign that applies to your approach: on your right shortly before the junction,
    ///  and turned towards you. A give way or stop sign beats a priority sign.
    /// </summary>
    public static SignKind ForApproach(IReadOnlyList<RoutePoint> route, float entry, IEnumerable<RoadSign> signs)
    {
        var found = SignKind.None;
        foreach (var sign in signs)
        {
            int nearest = -1;
            float gap = float.MaxValue;
            for (int i = 0; i < route.Count; i++)
            {
                if (route[i].Distance < entry - Before || route[i].Distance > entry + After) continue;
                float d = Vector2.Distance(Flat(sign.Position), Flat(route[i].Position));
                if (d < gap && MathF.Abs(sign.Position.Y - route[i].Position.Y) < MaxHeight) (nearest, gap) = (i, d);
            }
            if (nearest < 0 || gap > Verge) continue;

            Vector2 heading = Flat(route[Math.Min(nearest + 1, route.Count - 1)].Position
                                   - route[Math.Max(nearest - 1, 0)].Position);
            if (heading.LengthSquared() < 1e-6f) continue;
            heading = Vector2.Normalize(heading);

            Vector2 offset = Flat(sign.Position - route[nearest].Position);
            if (Vector2.Dot(offset, new Vector2(-heading.Y, heading.X)) < 0.5f) continue; // not on your right
            // A sign meant for you has its node pointing the way you travel.
            if (Vector2.Dot(Vector2.Normalize(Flat(sign.Facing)), heading) < 0.7f) continue;

            if (sign.Kind == SignKind.Stop) return SignKind.Stop;
            if (sign.Kind == SignKind.GiveWay || found == SignKind.None) found = sign.Kind;
        }
        return found;
    }

    private static Vector2 Flat(Vector3 v) => new(v.X, v.Z);
}
