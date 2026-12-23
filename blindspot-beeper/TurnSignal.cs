using System.Diagnostics;
using System.Numerics;
using System.Reflection;

using ETS2LA.Backend;
using ETS2LA.Game.Output;
using ETS2LA.Game.Data;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Puts the indicator on well before a turn on your route, going by the same junction data
///  ETS2LA only reads once you are inside it.
///
///  Pathfinding takes an indicator it did not start as an order to change lanes. While ours is
///  on, we tell it that it started it (two private fields); it then cancels it after the turn.
///  If those fields ever go missing, nothing is signalled.
/// </summary>
internal class TurnSignal
{
    private readonly ControlChannelDefinition channel = new() { Id = "BlindSpotBeeper.TurnSignal", Timeout = 0.5f };

    private PlannedItem? junction;   // ours is on for this one
    private PlannedItem? done;       // already dealt with
    private double pressedAt;
    private int side;

    private void Release()
    {
        junction = null;
        Rig.TurnSignal = 0;
    }

    /// <summary>Switches ours off, for when Pathfinding is not running to do it.</summary>
    public void Cancel(int blinker)
    {
        if (junction != null && blinker == side) Indicator.Press(channel, side);
        Release();
    }

    public void Step(PlannedPathData? planned, Unit truck, float speed, int blinker, double now)
    {
        try
        {
            PlannedItem[] items = planned?.PlannedPath.ToArray() ?? Array.Empty<PlannedItem>();
            if (junction != null) Keep(items, blinker, now);
            else if (planned != null && blinker == 0 && speed > 2f && !Rig.PassingOpposite) Look(planned, items, truck, speed, now);
        }
        catch { Release(); } // the path can change under us
    }

    private void Keep(PlannedItem[] items, int blinker, double now)
    {
        int at = Array.IndexOf(items, junction);
        // No route at all and Pathfinding stops early, never getting to cancel it.
        if (items.Length == 0) { Cancel(blinker); return; }
        // Behind you, or the route changed: let go and Pathfinding switches it off.
        if (at < 0) { Release(); return; }
        // Switched off by you or the wheel.
        if (now - pressedAt > 1.5 && blinker != side) { done = junction; Release(); return; }
        // A lane change has turned up first: that needs the indicator, and maybe the other one.
        if (items.Take(at).Any(i => i.targetLaneIndex != 0))
        {
            if (blinker == side) Indicator.Press(channel, side);
            Release();
            return;
        }
        PathfindingLink.Hold();
    }

    private void Look(PlannedPathData planned, PlannedItem[] items, Unit truck, float speed, double now)
    {
        if (items.Length == 0) return;
        if (items[0].prefabPath is { } inside)
        {
            // In a roundabout: signal out of it, just before your exit. Pathfinding switches it off once you are out.
            if (ReferenceEquals(items[0], done) || !Roundabout(inside)) return;
            float left = items[0].GetLength() - planned.GetFactorForPoint(truck.Origin) * planned.TotalLength - truck.Front;
            if (!ChangeMath.SignalOut(left, speed) || !PathfindingLink.Ready() || !PathfindingLink.Hold()) return;
            int way2 = ExitSide(planned, items[0].GetLength());
            Indicator.Press(channel, way2);
            (junction, side, pressedAt) = (items[0], way2, now);
            Rig.TurnSignal = way2;
            Rig.Report($"Turn signal: {(way2 < 0 ? "left" : "right")}, leaving the roundabout in {left:F0} m");
            return;
        }

        if (ExitCoach.Wants != 0) return;     // it still has to get you into that lane
        float lead = Math.Clamp(speed * 6f, 60f, 180f);
        float here = planned.GetFactorForPoint(truck.Origin) * planned.TotalLength, start = 0f;
        foreach (var item in items)
        {
            if (start - here > lead || item.targetLaneIndex != 0) return; // a lane change comes first
            // Roundabouts are left to Pathfinding: their entry curve says right even when you go
            // straight on, and the right time to signal is just before your exit.
            if (item.prefabPath is { } round && Roundabout(round)) return;
            int way = item.prefabPath is { } path ? Way(path.Curves.Select(c => (int)c.Blinker)) : 0;
            if (way != 0)
            {
                if (ReferenceEquals(item, done) || !PathfindingLink.Ready() || !PathfindingLink.Hold()) return;
                Indicator.Press(channel, way);
                (junction, side, pressedAt) = (item, way, now);
                Rig.TurnSignal = way;
                Rig.Report($"Turn signal: {(way < 0 ? "left" : "right")}, {MathF.Max(start - here, 0f):F0} m before the junction");
                return;
            }
            start += item.GetLength();
        }
    }

    // Leaving bends away from the island: right where traffic keeps right, left where it keeps left.
    private static int ExitSide(PlannedPathData planned, float end)
    {
        Vector3? At(float d) { try { return planned.InterpolateDist(d, affectLaneChange: false)?.Position; } catch { return null; } }
        if (At(end - 22f) is not { } a || At(end - 17f) is not { } b || At(end - 5f) is not { } c || At(end - 0.5f) is not { } e) return 1;
        float turned = (b.X - a.X) * (e.Z - c.Z) - (b.Z - a.Z) * (e.X - c.X);   // above 0: to the right
        return turned < -2f ? -1 : 1;
    }

    private static readonly Dictionary<object, bool> rounds = new();

    /// <summary>A junction where some lanes lead back into themselves.</summary>
    private static bool Roundabout(PrefabPath path)
    {
        var descriptor = path.Prefab.Descriptor;
        if (descriptor == null) return false;
        lock (rounds)
        {
            if (rounds.TryGetValue(descriptor, out bool known)) return known;
            if (rounds.Count > 300) rounds.Clear();
            bool loop = false;
            for (int i = 0; i < descriptor.NavCurves.Count && !loop; i++)
            {
                var seen = new HashSet<int>();
                var next = new Stack<int>(descriptor.NavCurves[i].NextLines);
                while (next.Count > 0)
                {
                    int n = next.Pop();
                    if (n < 0 || n >= descriptor.NavCurves.Count || !seen.Add(n)) continue;
                    foreach (int m in descriptor.NavCurves[n].NextLines) next.Push(m);
                }
                loop = seen.Contains(i);
            }
            return rounds[descriptor] = loop;
        }
    }

    /// <summary>Game values: 2 is a right indicator, 4 a left one. The first one along the way wins.</summary>
    private static int Way(IEnumerable<int> blinkers) =>
        blinkers.FirstOrDefault(b => b is 2 or 4) switch { 2 => 1, 4 => -1, _ => 0 };
}
