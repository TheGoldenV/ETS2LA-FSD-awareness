# FSD Awareness for ETS2LA

A third-party plugin for ETS2LA (Euro Truck Simulator 2 Lane Assist). It adds awareness around ETS2LA's own driving: cross-traffic and collision braking, merge help, early turn signals, toll-booth guidance, map-lane keeping when the route is lost, a queue push, a steering limiter, and a wrong-side recovery. Each feature has its own switch in the plugin's options.

Status: experimental, tested by driving. Use at your own risk and keep your hands near the wheel.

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
