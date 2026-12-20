# Builds FSD Awareness and copies it into ETS2LA. Close ETS2LA first.
$ErrorActionPreference = "Stop"
$dotnet = "$env:LOCALAPPDATA\Microsoft\dotnet\dotnet.exe"
if (-not (Test-Path $dotnet)) { $dotnet = "dotnet" }
& $dotnet build "$PSScriptRoot\FsdAwareness.csproj" -c Release
if ($LASTEXITCODE -ne 0) { throw "Build failed" }
$plugins = "$env:LOCALAPPDATA\ETS2LA\current\Plugins"
Copy-Item "$PSScriptRoot\bin\Release\net10.0\FsdAwareness.dll" $plugins
"Installed to $plugins"
