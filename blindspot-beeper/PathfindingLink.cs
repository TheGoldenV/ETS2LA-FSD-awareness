using System.Diagnostics;
using System.Reflection;

using ETS2LA.Backend;

namespace BlindSpotBeeper;

/// <summary>
///  Lets us put the indicator on without Pathfinding taking it as an order to change lanes: we
///  tell it that it started the indicator itself (two private fields), and it cancels it a second
///  after we stop saying so. If those fields ever go missing, Ready is false and nothing signals.
/// </summary>
internal static class PathfindingLink
{
    private static object? pathfinding;
    private static FieldInfo? started, sinceIndicate;

    public static bool Ready()
    {
        var plugin = PluginBackend.Current.PluginHandler?.LoadedPlugins.ToArray()
            .FirstOrDefault(p => p.GetType().Name == "PathfindingPlugin");
        if (plugin == null) return false;
        if (!ReferenceEquals(plugin, pathfinding))
        {
            const BindingFlags Hidden = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;
            pathfinding = plugin;
            started = plugin.GetType().GetField("didStartIndicate", Hidden);
            sinceIndicate = plugin.GetType().GetField("sinceLastIndicate", Hidden);
        }
        return started != null && sinceIndicate != null && IndicatorsOn(plugin.GetType().Assembly);
    }

    // With its own indicators switched off, Pathfinding would never cancel ours.
    private static bool IndicatorsOn(Assembly assembly)
    {
        Type? settings = assembly.GetTypes().FirstOrDefault(t => t.Name == "PathfindingSettings");
        object? current = settings?.GetProperty("Current", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static)?.GetValue(null);
        return current != null && settings!.GetField("EnableIndicators")?.GetValue(current) is true;
    }

    /// <summary>Pathfinding holds the indicator that is on for its own.</summary>
    public static bool Its()
    {
        try { return Ready() && started!.GetValue(pathfinding) is true; }
        catch { return false; }
    }

    /// <summary>Has to be called all the while, or Pathfinding cancels the indicator after a second.</summary>
    public static bool Hold()
    {
        if (started == null || sinceIndicate?.GetValue(pathfinding) is not Stopwatch since) return false;
        since.Restart();
        started.SetValue(pathfinding, true);
        return true;
    }
}
