# FSD Awareness for ETS2LA

A third-party plugin for ETS2LA (Euro Truck Simulator 2 Lane Assist). It adds awareness around ETS2LA's own driving: cross-traffic and collision braking, merge help, early turn signals, toll-booth guidance, map-lane keeping when the route is lost, a queue push, a steering limiter, and a wrong-side recovery. Each feature has its own switch in the plugin's options.

![In the cab: the panels on the left, the green, purple and blue lines on the road](docs/in-game-1.jpg)

![On a road with the route and lane lines drawn ahead](docs/in-game-2.jpg)

The lines drawn on the road: **blue** is ETS2LA's planned route, **purple** is the game's GPS route, **green** is the map lane the plugin follows. The panels on the left show what each feature is doing and why.

Close-ups of the small panels (these are in-game ImGui windows, shown here enlarged):

| Merge Helper, with the status of Queue push, the steering limiter and wrong-side recovery | Cross Traffic | FSD Awareness |
|---|---|---|
| ![Merge Helper panel](docs/panel-merge-helper.png) | ![Cross Traffic panel](docs/panel-cross-traffic.png) | ![FSD Awareness panel](docs/panel-fsd-awareness.png) |

Status: experimental, tested by driving. Use at your own risk and keep your hands near the wheel.

## Features

Each one has its own switch in the plugin's options, and the panels say what it is doing and why.

**Traffic and braking**
- Cross-traffic watch at junctions: priority, who is coming from left, right and across, and a go / wait call.
- Collision braking over ETS2LA's cruise control, with a log line saying exactly what it braked for.
- Collision warnings that account for traffic on its own side of the road, and for traffic lights deciding who goes.
- Give-way hold, and a speed-limit guard that stops the speed being capped at 20 km/h by mistake.
- Near-destination rule, so the last stretch to a company gate is not treated like a junction.

**Lane changes, merging and overtaking**
- Blind-spot warning with a capped hold, so it cannot hold you back for ever.
- Merge helper: adjusts speed to reach a gap on ramps and joins.
- Early turn signals before junctions and merges, including a merge notice.
- Two-way overtake and auto overtake, with a "don't overtake: oncoming" warning.
- Queue push: in a dead queue with the left lane moving, stops short, noses into the left lane and holds it until the queue is passed. It stays out of oncoming lanes and does nothing at traffic lights.

**When the route or the road goes wrong**
- Lane keep: when the route is lost, follows the map lane (the green line) instead.
- Route hold: stops and holds the truck if the route is lost and nobody is steering.
- Steering limiter: above 50 km/h, if the steering suddenly asks for far more than the road needs, holds the wheel and slows down.
- Crash recovery: after a crash it holds a spun truck and calls you, or backs off from a stopped vehicle and puts the truck back in drive.
- Wrong-side recovery: stopped for 10 s on the wrong side facing a stopped car, it backs off if needed, indicates right, and creeps back into your lane.

**Toll booths and barriers**
- Toll guide: steers the truck through the booth opening.
- Barrier handling: presses Enter at a lowered barrier, then inches closer in steps; saves a photo of each barrier for later tuning.

**Seeing what it does**
- AR lines on the road: blue is ETS2LA's planned route, purple is the game's GPS route, green is the map lane the plugin follows.
- Overview and Merge Helper windows with a status line for each feature.
- A "why" log of every brake, steer and signal, plus recordings of events (numpad tags let you flag a problem while driving) for replaying offline.

## Build

Needs .NET 10 and an ETS2LA install (the project references its DLLs from `%LOCALAPPDATA%\ETS2LA\current`).

    cd fsd-awareness
    dotnet build FsdAwareness.csproj -c Release

Copy `bin/Release/net10.0/FsdAwareness.dll` into `%LOCALAPPDATA%\ETS2LA\current\Plugins\` and restart ETS2LA.

## Tests

The logic that does not need the game is covered by an offline suite:

    cd tools/crosstest
    dotnet run -c Release

## Layout

- `blindspot-beeper/` shared helpers and the older window/overlay plugins
- `cross-traffic/` the driving logic
- `fsd-awareness/` the merged plugin host, switches and AR lines
- `tools/crosstest/` offline tests
