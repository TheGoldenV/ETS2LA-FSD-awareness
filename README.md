# FSD Awareness for ETS2LA

An independent, third-party plugin for ETS2LA (Euro Truck Simulator 2 Lane Assist). It adds awareness around ETS2LA's own driving: it watches cross traffic, helps with merging and exits, gets the truck through toll booths and tight spots, follows the map lane when the route is lost, and shows all of it on the road and in ETS2LA's Visualization page.

This repository holds only this plugin's own source. It contains no files from ETS2LA or from the game, changed or unchanged. You need your own ETS2LA install to build and run it.

![In the cab: the panels on the left, the green, purple and blue lines on the road](docs/in-game-1.jpg)

![On a road with the route and lane lines drawn ahead](docs/in-game-2.jpg)

The lines drawn on the road: **blue** is ETS2LA's planned route, **purple** is the game's GPS route, **green** is the map lane the plugin follows.

Status: **experimental**. It steers, brakes and signals by itself. It has been driven by one person on one PC, and some of the newer features have only been tested offline. Use it at your own risk and stay ready to take over: steering or a pedal overrides nearly everything it does.

## Features

Everything is on when you first start it, except where it says otherwise. Each feature has its own switch in the FSD Awareness window, and that window says what was done and why. Hold ETS2LA's overlay key to click in it.

**Traffic and braking**
- Cross-traffic watch at junctions: priority, who is coming from left, right and across, and a go / wait call.
- Collision braking over ETS2LA's cruise control, with a line saying exactly what it braked for.
- Give-way hold, and a guard against the speed being capped at 20 km/h by mistake.
- Bend speed: slows down in time for a bend or exit that is too tight for your speed.
- Catch the green light: eases off early for a red light whose timing it has seen.
- Swerve: when braking alone would hit the vehicle ahead, steers onto the free emergency lane while braking.

**Lane changes, merging and overtaking**
- Blind-spot warning, with a limited hold.
- Merge helper: adjusts speed to reach a gap on ramps and joins.
- Exit coach: works out which lane the route needs at the next exit or fork and moves over in time, one lane after the other.
- Early turn signals before turns and merges.
- Lane change guard: cancels lane changes that come too late before a junction or go into a taken lane.
- Overtaking on roads with two lanes your way and on two-way roads, with a "don't overtake: oncoming" warning.
- Queue push: in a dead queue with the left lane moving, noses into the left lane. It stays out of oncoming lanes.
- Emergency lane in motorway jams: passes a standing queue at up to 30 km/h.
- Turn desire: your own indicator means "take that road".

**When the route or the road goes wrong**
- Lane keep: when the route is lost, follows the map lane (the green line) instead.
- Repair of the planned route while driving: late lane changes, sideways jumps between junctions, car-only toll lanes.
- Pull over when lost: on a motorway with nothing steering, moves onto the emergency lane and stops.
- Steering limiter: above 50 km/h, if the steering suddenly asks for far more than the road needs, holds the wheel and slows down.
- Crash recovery, rollback guard, and wrong-side recovery.

**Tight spots, toll booths and destinations**
- Virtual lidar: reads booths, poles, walls and barriers around you from your own game files.
- Steers the whole rig, trailer and oversized loads included, past what the route would hit, and stops when there is no way through.
- Backs up and goes round when it stands in front of something. *New, not yet tried in the game.*
- Toll guide: steers through the middle of booths, and presses Enter at a lowered barrier.
- Drives onto the delivery mark at the end of the job and opens the delivery screen. You choose there.
- Fuel and rest advice, and trucker manners (thanks with the hazard lights, warns those behind of a queue).

**Seeing what it does**
- AR drive view: the way ahead as a ribbon, the room left and right at the tightest spot, and where it will stop.
- ETS2LA's Visualization page also shows booths, walls and barriers as grey shapes, orange where they come close.

| Toll booths (light) | Motorway barriers (dark) |
|---|---|
| ![Grey shapes of toll booths and walls around the truck](docs/visualiser-booth-light.jpg) | ![Barriers along a motorway](docs/visualiser-highway-dark.jpg) |

Close-ups of the small panels:

| Merge Helper | Cross Traffic | FSD Awareness |
|---|---|---|
| ![Merge Helper panel](docs/panel-merge-helper.png) | ![Cross Traffic panel](docs/panel-cross-traffic.png) | ![FSD Awareness panel](docs/panel-fsd-awareness.png) |

## What it writes, and what it changes in ETS2LA

- **A small text diary** of what it did and why, in `%LOCALAPPDATA%\ETS2LA\CrossTrafficEvents`: `diary.log`, at most 2 MB, plus the one before it. There are no screenshots and no recordings. Next to it is `places.json`, a list of delivery places read once from your game files.
- **Its settings**, in ETS2LA's own settings folder.
- **The Visualization page**: while its visualization is on, it adds its overlay to ETS2LA's page file, keeps a backup beside it, and takes the overlay out again when switched off.
- **In memory only**: it repairs the planned route, and it fills ETS2LA's lists of junctions and roads in one go when you start. Otherwise ETS2LA can report "Prefab token ... not found in prefab path cache" for the first seconds, and the route, the steering and the visualization stop meanwhile.

Nothing is sent over the internet. The visualization talks to your own PC only (localhost).

## Build and install

Needs Windows, the .NET 10 SDK and an ETS2LA install (the project uses its DLLs from `%LOCALAPPDATA%\ETS2LA\current`).

    cd fsd-awareness
    dotnet build FsdAwareness.csproj -c Release

Close ETS2LA, copy `bin/Release/net10.0/FsdAwareness.dll` into `%LOCALAPPDATA%\ETS2LA\current\Plugins\` and start ETS2LA again. `build.ps1` does both steps. To remove it, switch the plugin off once (that takes the overlay out of the page), close ETS2LA and delete the DLL.

If ETS2LA changes a lot in an update, the plugin may need a new build.

## Tests

Two offline suites; neither needs the game to run:

    cd tools/crosstest
    dotnet run -c Release

    cd tools/autotest
    dotnet run -c Release

A few checks in the second one read the game's own files and are skipped without them. Set `ETS2_GAME` if your game is not in Steam's usual folder.

## Layout

- `fsd-awareness/` the plugin ETS2LA loads: features, switches, the window
- `cross-traffic/` traffic, braking, lane keeping, recovery
- `blindspot-beeper/` blind spots, merging, exits, signals, overtaking, visualization
- `autonomy/` virtual lidar, tight spots, destinations, AR drive view
- `tools/` the offline tests
