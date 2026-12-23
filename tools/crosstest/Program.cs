using System.Numerics;
using CrossTraffic;

int failed = 0;
string part = args.FirstOrDefault() ?? "";
void Check(string name, bool ok) { if (!ok) failed++; Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {name}"); }

// You drive north (-Z). A crossroads is centred 50 m ahead. East is +X.
Vector3 P(float x, float z) => new(x, 0, z);
Vector3[] Line(Vector3 a, Vector3 b) => Enumerable.Range(0, 21).Select(i => Vector3.Lerp(a, b, i / 20f)).ToArray();
List<RoutePoint> Route(params Vector3[] corners)
{
    var r = new List<RoutePoint>(); float s = 0;
    for (int c = 0; c < corners.Length - 1; c++)
    {
        float len = Vector3.Distance(corners[c], corners[c + 1]);
        for (float d = 0; d < len; d += 2) r.Add(new RoutePoint(Vector3.Lerp(corners[c], corners[c + 1], d / len), s + d));
        s += len;
    }
    return r;
}
var straight = Route(P(2, 0), P(2, -120));
var mine = Line(P(2, -40), P(2, -60));
var eastbound = new Lane(Line(P(-10, -48), P(14, -48)), 12);
var westbound = new Lane(Line(P(14, -52), P(-10, -52)), 12);
var oncoming  = new Lane(Line(P(-2, -60), P(-2, -40)), 5);
var lanes = new[] { eastbound, westbound, oncoming, new Lane(mine, 5) };

var c = Junction.Analyze(straight, mine, 5, false, lanes)!;
Check($"side road gives way (entry {c.Entry:F0} m)", c.Verdict == Verdict.GiveWay && c.Turn == Turn.Straight && c.Entry is > 35 and < 42);
Check("main road has priority", Junction.Analyze(straight, mine, 12, false, new[] { new Lane(eastbound.Points, 5) })!.Verdict == Verdict.Priority);
Check("equal numbers", Junction.Analyze(straight, mine, 12, false, lanes)!.Verdict == Verdict.Equal);
Check("traffic lights", Junction.Analyze(straight, mine, 5, true, lanes)!.Verdict == Verdict.Lights);
Check("nothing crossing: not an intersection", Junction.Analyze(straight, mine, 5, false, new[] { oncoming, new Lane(mine, 5) }) == null);

var movers = new[]
{
    new Mover(1, P(-30, -48), P(12, 0)),   // from the left, heading east
    new Mover(2, P(40, -52), P(-10, 0)),   // from the right, heading west
    new Mover(3, P(-2, -100), P(0, 15)),   // oncoming in the other lane
};
var th = Junction.CrossThreats(straight, c, movers);
Check("left and right are the right way round", th.ContainsKey(From.Left) && th.ContainsKey(From.Right) && th[From.Left].Seconds < th[From.Right].Seconds);
Check("oncoming in own lane does not cross a straight drive", !th.ContainsKey(From.Oncoming));
Check("must wait", Junction.MustWait(c, th, 8, 25));
Check("empty road: go", !Junction.MustWait(c, new Dictionary<From, Threat>(), 8, 25));
Check("parked car ignored", Junction.CrossThreats(straight, c, new[] { new Mover(4, P(-8, -48), Vector3.Zero) }).Count == 0);

var left = Route(P(2, 0), P(2, -46), P(-4, -52), P(-60, -52));
var turnPath = new[] { P(2, -40), P(2, -46), P(0, -48), P(-2, -50), P(-4, -52), P(-10, -52) };
var cl = Junction.Analyze(left, turnPath, 12, false, new[] { new Lane(Line(P(-2, -60), P(-2, -40)), 12) })!;
var tl = Junction.CrossThreats(left, cl, new[] { movers[2] });
Check("left turn detected", cl.Turn == Turn.Left);
Check("left turn yields to oncoming", tl.ContainsKey(From.Oncoming) && Junction.MustWait(cl, tl, 5, 25));

Check("head-on in own lane", Junction.Oncoming(straight, 3, 20, 0, new[] { new Mover(5, P(2, -80), P(0, 20)) }) is { Seconds: < 4 });
Check("oncoming in other lane is no head-on", Junction.Oncoming(straight, 3, 20, 0, new[] { movers[2] }) == null);
Check("...but blocks pulling out left", Junction.Oncoming(straight, 3, 20, -1, new[] { movers[2] }) != null);
Check("...and not right", Junction.Oncoming(straight, 3, 20, 1, new[] { movers[2] }) == null);
Check("car ahead going your way ignored", Junction.Oncoming(straight, 3, 20, 0, new[] { new Mover(6, P(2, -40), P(0, -15)) }) == null);

var tracker = new Tracker();
tracker.Update(7, P(0, 0), 0);
Check("speed measured from movement", Vector3.Distance(tracker.Update(7, P(5, 0), 0.5).Velocity, P(10, 0)) < 0.1f);
if (part is "" or "a")
{
More.Run(Check, straight, c => Route(c));
AebTests.Run(Check);
First.Run(Check);
CalmTests.Run(Check);
TollTests.Run(Check);
LevelTests.Run(Check);
DiaryTests.Run(Check);
RecoveryTests.Run(Check);
LimitGuardTests.Run(Check);
LaneKeepTests.Run(Check);
WhyTests.Run(Check);
TollGuideTests.Run(Check);
ForkTests.Run(Check);
Dec11Tests.Run(Check);
InchTests.Run(Check);
FlickerTests.Run(Check);
WhyOffTests.Run(Check);
Dec12Tests.Run(Check);
HoldAtLineTests.Run(Check);
QueuePushTests.Run(Check);
SteerGuardTests.Run(Check);
WrongSideTests.Run(Check);
WarnTests.Run(Check);
RouteHoldTests.Run(Check);
}
if (part is "" or "b") Dec21Tests.Run(Check);
if (part is "" or "c") SwingTests.Run(Check);
if (part is "" or "d") ShoulderTests.Run(Check);
return failed;
