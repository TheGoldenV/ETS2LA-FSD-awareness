using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  Tells a signal you gave from one ETS2LA or this plugin pressed: every press of theirs goes over ETS2LA's own message
///  bus, so an indicator that comes on with none sent in the last moment is yours.
/// </summary>
public sealed class SignalWatch
{
    private const double Theirs = 1.5;      // s a press of theirs takes to show, with room to spare
    private int was, mine;

    /// <param name="sinceProgram">Seconds since any program pressed the stalk.</param>
    /// <param name="pathfindings">Pathfinding says the indicator that is on is its own.</param>
    /// <returns>The side of a signal you gave this moment (0 none), and whether you took yours back.</returns>
    public (int Given, bool Cancelled) Step(int blinker, double sinceProgram, bool pathfindings)
    {
        if (blinker == was) return default;
        was = blinker;
        bool you = sinceProgram > Theirs;
        if (blinker != 0)
        {
            mine = you && !pathfindings ? blinker : 0;
            return (mine, false);
        }
        bool cancelled = mine != 0 && you;
        mine = 0;
        return (0, cancelled);
    }
}

/// <summary>What the turn desire sees this tick. Find: the road on that side within so many metres, moving over in so many.</summary>
public readonly record struct DesireView(
    double Now, bool Allowed, bool YouSteer, int Given, bool Cancelled, float Speed, Vector3 Front, Vector3 Forward,
    bool SideFree, Func<int, float, float, (LanePath Path, int Lanes)?> Find,
    bool SignalOn = true,                       // the indicator is still on, on the side you gave (or a program flipped it over)
    bool Changing = false,                      // changing lanes, or getting back in from the oncoming one: that is what the signal was for
    Func<LanePath, bool>? RouteToo = null);     // the blue route takes this road as well

/// <summary>Path: steer along this. Limit: m/s it can be driven at now. SignalOff: the turn is made, switch the indicator off.</summary>
public readonly record struct DesireOut(LanePath? Path, float Limit, string? Panel, string? Note, bool SignalOff = false);

/// <summary>
///  Your own signal means "take that road": the next off-ramp, filling station or side street on that side, a sharp turn
///  included. Beats the blue route and the purple GPS line until the turn is made, you switch the signal off, or you steer.
/// </summary>
public sealed class TurnDesire
{
    public enum State { Off, Looking, Going }
    public State Now { get; private set; }
    public int Side { get; private set; }
    /// <summary>Metres to where it turns off; below 0 past it. Null: not known.</summary>
    public float? Exit { get; private set; }
    public LanePath? Path => Now == State.Going ? path : null;
    public string Status { get; private set; } = "off (signal to use it)";
    /// <summary>When a turn was last made: the blue route still runs the old way for a moment.</summary>
    public double DoneAt { get; private set; } = -100;

    private const double Longest = 60;      // s it goes on looking
    private const float Lateral = 1.4f;     // m/s² sideways in a street corner; about 2.5 on a ramp. A loaded trailer stays upright
    private LanePath? path;
    private bool moving, signalled, changed;
    private double onAt = -100, changedAt = -100;
    private float held;
    private double drivenAt = -100;
    private float over;
    private double since, lookedAt = -100;
    private (LanePath Path, int Lanes)? seen;

    /// <summary>Whether the blue route, or beyond its end the GPS, takes this road too: then lane assist drives it, as ever.</summary>
    public static bool Shared(LanePath path, IReadOnlyList<Vector3>? route, IReadOnlyList<Vector3>? gps)
    {
        if (path.Exit is not { } exit) return false;
        float length = LaneSight.Length(path);
        int with = 0;
        if (route is { Count: > 2 })
            for (float d = exit + 10f; d <= MathF.Min(exit + 70f, length); d += 10f)
            {
                var (p, way) = path.At(d);
                // Past the last point it says nothing any more.
                if (Vector2.Dot(p - new Vector2(route[^1].X, route[^1].Z), way) > 0f) break;
                if (LanePath.ToLine(route, new Vector3(p.X, route[0].Y, p.Y)) > 3f) return false;
                with++;
            }
        if (with >= 4) return true;
        if (gps is not { Count: > 1 } || length < exit + 60f) return false;
        for (float d = exit + 60f; d <= MathF.Min(exit + 110f, length); d += 25f)
        {
            var (p, _) = path.At(d);
            if (LanePath.ToLine(gps, new Vector3(p.X, gps[0].Y, p.Y)) > 7f) return false;
        }
        return true;
    }

    public static float Within(float speed) => Math.Clamp(speed * 7f, 60f, 200f);

    public DesireOut Step(in DesireView v)
    {
        string side = Side < 0 ? "left" : "right";
        if (!v.Allowed)
        {
            bool going = Now == State.Going;
            Stop("off: assists not engaged, or no lane steering");
            return new(null, 999f, null, going ? "Turn desire: assists off, let go" : null);
        }
        if (v.Given != 0 && !(Now == State.Going && v.Given == Side))
        {
            Side = v.Given;
            side = Side < 0 ? "left" : "right";
            Now = State.Looking;
            path = null;
            seen = null;
            Exit = null;
            (since, lookedAt, signalled) = (v.Now, -100, false);
            (onAt, changed) = (v.Now, v.Changing);
            if (v.Changing) changedAt = v.Now;
            if (v.Changing) return Say($"desire: {side}, lane change first") with { Note = $"Turn desire: you signalled {side}, a lane change comes first" };
            var first = Look(v, side);
            return first with { Note = first.Note ?? $"Turn desire: you signalled {side}, looking for a road on that side" };
        }
        if (Now == State.Off) return new(null, 999f, null, null);
        // Signal out, wish out, whoever switched it off: 22 Dec 00:53:11 it carried on into a blocked street, as a switch-off only
        // counted with no program's press in the 1.5 s before. Only once the corner has begun is it driven to the end.
        bool begun = Now == State.Going && !moving && Exit < 3f;
        if (v.SignalOn) onAt = v.Now;
        if (Now == State.Going && !begun && !signalled && v.Now - onAt > 0.4)
        {
            Stop("off (signal to use it)");
            return new(null, 999f, null, $"Turn desire: the {side} signal is out, dropped");
        }
        if (v.Cancelled && !begun)
        {
            Stop("off (signal to use it)");
            return new(null, 999f, null, $"Turn desire: {side} cancelled, you switched the signal off");
        }
        if (Now == State.Looking)
        {
            // 21 Dec 23:57:57: a left signal at 107 km/h was used for a lane change, and 1 s after it had gone out the wish
            // still took over the ramp the truck was on, braked to 44 km/h and scraped along its left side.
            if (!v.SignalOn && v.Now - onAt > 0.4)
            {
                Stop("off (signal to use it)");
                return new(null, 999f, null, $"Turn desire: the {side} signal is out" + (changed ? " after a lane change" : "") + ", dropped");
            }
            if (!v.SignalOn) return Say($"desire: {side}, signal out");      // nothing is taken on a signal that is out
            if (v.Changing) { (changed, changedAt) = (true, v.Now); return Say($"desire: {side}, lane change first"); }
            // Time to switch it off after the change: still on after that, it is meant for a road.
            if (v.Now - changedAt < 2.5) return Say($"desire: {side}, lane change done");
            return Look(v, side);
        }

        if (v.YouSteer)
        {
            Stop("off: you steered");
            return new(null, 999f, null, "Turn desire: you steered, let go");
        }
        if (path!.Locate(v.Front) is not { } here || MathF.Abs(here.Side) > (v.Speed < Swing.Fastest ? HeldLine.FarSlow : 3.5f))
        {
            Stop("off: lost the line");
            return new(null, 999f, "STEER YOURSELF: turn desire lost its line", "Turn desire: lost the line, let go. Steer yourself");
        }
        if (moving && here.Along > over + 3f)
        {
            // In the lane beside: from here the turn may start, or one more lane is to go.
            var road = v.Now - lookedAt >= 0.2 ? v.Find(Side, Within(v.Speed), over) : null;
            if (v.Now - lookedAt >= 0.2) lookedAt = v.Now;
            if (road is { } r && (r.Lanes == 0 || v.SideFree))
            {
                path = r.Path;
                moving = r.Lanes > 0;
                Exit = path.Exit;
                return Drive(v, 0f, side, moving ? $"Turn desire: one more lane {side}" : $"Turn desire: in the lane it leaves from, {Exit:F0} m to go", false);
            }
        }
        float left = LaneSight.Of(path, v.Front, v.Forward, v.Speed).Left;
        if (path.Exit is { } at) Exit = at - here.Along;
        if (Exit is { } gone && !moving)
        {
            // Made: round the corner and straight again, or well down a ramp that leaves gently.
            Vector2 before = path.At(path.Exit!.Value).Direction, sight = new(v.Forward.X, v.Forward.Z);
            float turned = MathF.Abs(MathF.Atan2(before.X * sight.Y - before.Y * sight.X, Vector2.Dot(before, sight)));
            float heading = MathF.Abs(LaneSight.Of(path, v.Front, v.Forward, v.Speed).Heading);
            if ((gone < -35f && heading < 0.2f && turned > 0.6f) || gone < -100f || left < 12f)
            {
                DoneAt = v.Now;
                Stop("off (signal to use it)");
                return new(null, 999f, null, $"Turn desire: turned {side}, handing back", !signalled);
            }
        }
        else if (left < 12f)
        {
            Stop("off: no lane ahead");
            return new(null, 999f, null, "Turn desire: no lane ahead, let go");
        }
        bool off = !signalled && Exit < -15f;
        if (off) signalled = true;
        return Drive(v, here.Along, side, null, off);
    }

    private DesireOut Look(in DesireView v, string side)
    {
        if (v.Now - since > Longest)
        {
            Stop("off (signal to use it)");
            return new(null, 999f, null, $"Turn desire: no road on the {side} in {Longest:F0} s, dropped");
        }
        float reach = Within(v.Speed), across = Math.Clamp(v.Speed * 3f, 18f, 80f);
        if (v.Now - lookedAt >= 0.2)
        {
            lookedAt = v.Now;
            seen = v.Find(Side, reach, across);
            Exit = seen?.Path.Exit;
        }
        if (seen is not { } road) return Say($"desire: {side}, no road there within {reach:F0} m yet");
        if (road.Lanes > 0 && !v.SideFree) return Say($"desire: {side}, waiting for the lane beside to clear");
        // Far off the lane assist can go on; close to it the wheel must be ours before it steers past.
        if (road.Lanes == 0 && road.Path.Exit > MathF.Max(50f, 4.5f * v.Speed)) return Say($"desire: {side}, exit in {road.Path.Exit:F0} m");
        if (v.RouteToo?.Invoke(road.Path) == true) return Say($"desire: {side}, the blue route goes there too");
        Now = State.Going;
        path = road.Path;
        moving = road.Lanes > 0;
        over = across;
        return Drive(v, 0f, side, moving ? $"Turn desire: moving one lane {side}, the turn leaves from there"
                                         : $"Turn desire: taking the road on the {side}, {Exit:F0} m ahead", false);
    }

    private DesireOut Drive(in DesireView v, float along, string side, string? note, bool signalOff)
    {
        var ahead = new List<Vector2>();
        for (float d = MathF.Max(along, 0f); d <= along + 150f; d += 2.5f) ahead.Add(path!.At(d).Position);
        float limit = BendSpeed.Limit(ahead, Lateral, 1.8f, fine: true);
        if (limit > 6f) limit = MathF.Min(limit * 1.25f, 6f + (limit - 6f) * 2f);
        // Half way round there is less bend left ahead: no speeding up until the trailer is round too.
        limit = drivenAt < v.Now - 1 ? limit : MathF.Min(limit, held + 0.8f * (float)(v.Now - drivenAt));
        (held, drivenAt) = (limit, v.Now);
        string text = moving ? $"desire: {side}, moving over a lane" + (Exit is { } e ? $", exit in {e:F0} m" : "")
            : Exit > 0f ? $"desire: {side}, exit in {Exit:F0} m" : $"desire: {side}, turning";
        Status = text["desire: ".Length..];
        return new(path, limit, text.ToUpperInvariant(), note, signalOff);
    }

    private DesireOut Say(string text)
    {
        Status = text["desire: ".Length..];
        return new(null, 999f, text.ToUpperInvariant(), null);
    }

    private void Stop(string status)
    {
        Now = State.Off;
        path = null;
        seen = null;
        moving = false;
        Exit = null;
        Status = status;
    }
}
