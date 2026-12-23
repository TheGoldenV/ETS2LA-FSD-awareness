namespace FsdAwareness;

/// <summary>
///  Pairs what the truck did (a lane change, an indicator, our braking or steering) with the
///  feature that asked for it in the seconds before, so every action reads as one line:
///  "lane change right ← Auto overtake: passing a 70 km/h vehicle". Nothing claimed it: ETS2LA's own route.
/// </summary>
public sealed class WhyLog
{
    public const double Window = 8;     // seconds a feature's reason counts for
    public const int Kept = 12;

    // Who may cause a lane change or an indicator. Lane guard, Blind spot hold and the blind spot
    // beeper only react to one, so they are never its cause.
    private static readonly string[] Movers =
        { "Auto overtake", "Junction change", "Merge helper", "Two-way overtake", "Early signal", "Turn signal" };

    private static readonly string[] Status = { "traffic shows from", "learning how far", "sightings" };

    private readonly object gate = new();
    private readonly List<(double T, string Who, string What)> claims = new();
    private readonly List<string> lines = new();

    public IReadOnlyList<string> Lines { get { lock (gate) return lines.ToArray(); } }

    /// <summary>A diary line from a feature, "Label: what and why".</summary>
    public void Claim(double now, string line)
    {
        int colon = line.IndexOf(':');
        if (colon <= 0 || colon > 24) return;
        string who = line[..colon].Trim();
        if (who == "Why") return; // our own lines
        // Reports of what a feature has learnt are not decisions: on 11 Dec "traffic shows from
        // about 297 m" was blamed for pathfinding's lane change.
        if (Status.Any(s => line.Contains(s, StringComparison.OrdinalIgnoreCase))) return;
        lock (gate)
        {
            claims.Add((now, who, line[(colon + 1)..].Trim()));
            claims.RemoveAll(c => now - c.T > 30);
        }
    }

    /// <summary>Something the truck did. <paramref name="who"/> when we know which feature did it.</summary>
    /// <param name="side">-1 left, +1 right, 0 none.</param>
    /// <param name="reason">What it gave as its reason at that moment; beats whatever it said before.</param>
    public string Action(double now, string clock, string action, int side, string? who = null, string? reason = null)
    {
        string what = side == 0 ? action : $"{action} {(side < 0 ? "left" : "right")}";
        string because;
        lock (gate)
        {
            var recent = claims.Where(c => now - c.T <= Window && c.T <= now + 0.5).Reverse().ToList();
            if (who != null && !string.IsNullOrWhiteSpace(reason)) because = $"{who}: {reason}";
            else if (who != null)
                because = recent.FirstOrDefault(c => c.Who == who) is { Who: not null } mine ? $"{mine.Who}: {mine.What}" : $"{who} (no reason given)";
            else
            {
                string mineSide = side < 0 ? "left" : "right", other = side < 0 ? "right" : "left";
                var movers = recent.Where(c => Movers.Contains(c.Who)).ToList();
                var pick = side == 0 ? movers.FirstOrDefault()
                    : movers.FirstOrDefault(c => Mentions(c.What, mineSide) && !Mentions(c.What, other))
                      is { Who: not null } same ? same
                    : movers.FirstOrDefault(c => !Mentions(c.What, other));
                because = pick.Who != null ? $"{pick.Who}: {pick.What}" : "ETS2LA's own route";
            }
            string line = $"{clock} {what} ← {because}";
            lines.Add(line);
            if (lines.Count > Kept) lines.RemoveAt(0);
            return line;
        }
    }

    private static bool Mentions(string text, string word) =>
        System.Text.RegularExpressions.Regex.IsMatch(text, $@"\b{word}\b", System.Text.RegularExpressions.RegexOptions.IgnoreCase);
}
