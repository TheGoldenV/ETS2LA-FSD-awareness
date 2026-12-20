using System.Text.RegularExpressions;

namespace BlindSpotBeeper;

/// <summary>Adds our overlay to ETS2LA's visualization page, and takes it out again.</summary>
public static class VizPage
{
    private const string Start = "<!--tgv-overlay-start-->", End = "<!--tgv-overlay-end-->";
    private const string Hook = "window.__tgvViz=";

    // Where the page creates its visualizer. The names around it change with every build.
    private static readonly Regex Created = new(@"let (\w+)=new (\w+)\(\{container:");

    /// <summary>The page with the overlay in it (replacing an older one), or null if it cannot be added.</summary>
    public static string? Add(string page, string script)
    {
        string clean = Remove(page);
        if (Created.Matches(clean).Count != 1 || clean.LastIndexOf("</body>", StringComparison.Ordinal) < 0) return null;
        clean = Created.Replace(clean, m => $"let {m.Groups[1].Value}={Hook}new {m.Groups[2].Value}({{container:");
        int body = clean.LastIndexOf("</body>", StringComparison.Ordinal);
        return clean.Insert(body, $"{Start}<script>\n{script}\n</script>{End}");
    }

    /// <summary>The page as it was before Add.</summary>
    public static string Remove(string page)
    {
        int from = page.IndexOf(Start, StringComparison.Ordinal), to = page.IndexOf(End, StringComparison.Ordinal);
        if (from >= 0 && to > from) page = page.Remove(from, to + End.Length - from);
        return page.Replace("=" + Hook + "new ", "=new ");
    }
}
