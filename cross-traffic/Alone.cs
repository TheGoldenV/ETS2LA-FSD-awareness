namespace CrossTraffic;

/// <summary>
///  Nobody has the wheel, at road speed, with the assists on. 23 Dec 07:21:00, 121 km/h: Pathfinding made a plan and threw it
///  away again on every tick (the truck was more than its 2.2 m beside it), so lane assist asked for nothing. There "was" a
///  route, so lane keep stayed out of it; the truck ran 3.6 s straight ahead, 5 m beside its lane, into the end of a barrier.
///  A route on paper steers nobody: what counts is whether lane assist asks for anything.
/// </summary>
public sealed class Alone
{
    public const float MinSpeed = 8f;       // m/s: slower, stopping is the better answer (RouteHold)
    public const float Near = 1.2f;         // m from the blue line for lane assist to have it back
    public const double After = 0.3;        // s without a word from lane assist
    public const double Fresh = 20;         // s since somebody last steered: else this is you driving with cruise control
    public const double Steady = 0.4;       // s it has to ask sensibly before it gets the wheel back

    /// <param name="Steered">The assists are on, in a mode in which they steer.</param>
    /// <param name="Ask">What lane assist asks for; null once it has been silent for 0.3 s.</param>
    /// <param name="Kept">Lane keep has the wheel for a reason of its own.</param>
    /// <param name="Other">Another part of ours is steering.</param>
    /// <param name="ToBlue">Metres to the blue line, 99 without one.</param>
    /// <param name="LastAsk">When it last asked for something, by its own message: a tick of ours can stall past it.</param>
    /// <param name="Calm">The most lane assist may ask for at this speed to be trusted.</param>
    public readonly record struct View(double Now, bool Steered, float Speed, float? Ask, bool Kept, bool YouAct, bool Other, float ToBlue, float Calm, double LastAsk = -100);

    private double askedAt = -100, calmSince = -1, yoursAt = -100;
    public bool Now { get; private set; }
    /// <summary>When it began.</summary>
    public double Since { get; private set; }

    /// <returns>Something for the diary when it begins or ends.</returns>
    public string? Step(in View v)
    {
        bool asks = v.Ask is { } a && a != 0f;
        if (v.YouAct) yoursAt = v.Now;
        if (!Now)
        {
            // The last word may be 0.3 s old already.
            if (asks || v.Kept) askedAt = v.Now;
            askedAt = Math.Max(askedAt, v.LastAsk);
            double silent = v.Now - askedAt;
            if (!v.Steered || v.Speed < MinSpeed || v.Other || v.Kept || asks || silent > Fresh || silent < (v.Ask == null ? 0.05 : After) || v.Now - yoursAt < 1) return null;
            Now = true;
            Since = v.Now;
            calmSince = -1;
            return $"nobody is steering at {v.Speed * 3.6f:F0} km/h ({(v.ToBlue > 50f ? "no route" : $"the blue line is {v.ToBlue:F1} m away and ETS2LA does not follow it")})";
        }
        string? end = !v.Steered ? "assists off" : v.YouAct ? "you steer" : v.Other ? "another helper steers" : v.Speed < 0.5f * MinSpeed && asks ? "slow enough for ETS2LA" : null;    // with no word from it, it stands and waits
        if (end == null)
        {
            // Its first word after a new plan can be full lock (07:21:03.6: -0.96 at 121 km/h).
            if (!asks || MathF.Abs(v.Ask!.Value) > v.Calm || v.ToBlue > Near) calmSince = -1;
            else if (calmSince < 0) calmSince = v.Now;
            if (calmSince < 0 || v.Now - calmSince < Steady) return null;
            end = "ETS2LA steers again";
        }
        Now = false;
        askedAt = v.Now;
        return $"{end} after {v.Now - Since:F1} s";
    }
}
