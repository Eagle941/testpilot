param(
    [Parameter(Mandatory = $true, Position = 0, HelpMessage = "Installed normal A32NX package root")]
    [string] $PackagePath,
    [switch] $SkipExampleFiles
)

$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot
$name = "testpilot-a32nx-replay"

function Write-PackageJson($Path, $Data) {
    [IO.File]::WriteAllText($Path, ($Data | ConvertTo-Json -Depth 4))
}

if (Get-Process FlightSimulator -ErrorAction SilentlyContinue) {
    throw "Close MSFS before installing the replay package."
}
$base = Get-Item -LiteralPath $PackagePath
if (-not $base.PSIsContainer -or $base.Name -eq $name) {
    throw "Expected the standard A32NX package directory: $PackagePath"
}
$destination = Join-Path $base.Parent.FullName $name
$marker = "$destination\testpilot-install.json"

$source = "$($base.FullName)\SimObjects\AirPlanes\FlyByWire_A320_NEO"
$manifest = [IO.File]::ReadAllText("$($base.FullName)\manifest.json") | ConvertFrom-Json
if (-not $manifest.package_version -or -not $manifest.minimum_game_version -or
    [IO.File]::ReadAllText("$source\aircraft.cfg") -notmatch '(?m)^\s*\[FLTSIM\.0\]') {
    throw "Invalid A32NX manifest or aircraft.cfg"
}
$minimum = [version]"1.40.4.0"
if ([version]$manifest.minimum_game_version -gt $minimum) { $minimum = [version]$manifest.minimum_game_version }

# The variation appends one cockpit section to the inherited A32NX panel.
$panel = [IO.File]::ReadAllText("$source\panel\panel.cfg")
$sections = @([regex]::Matches($panel, '(?im)^\s*\[VCockpit(\d+)\]') | ForEach-Object { [int]$_.Groups[1].Value })
if ($sections.Count -eq 0 -or (Compare-Object (1..$sections.Count) $sections)) {
    throw "Expected consecutive [VCockpitN] sections starting at 1 in the A32NX panel."
}
$next = ($sections.Count + 1).ToString("D2")

# MSFS layout paths use forward slashes and exclude package metadata.
$aircraft = "SimObjects/AirPlanes/TestPilot_A32NX_Replay"
$panelDir = "$aircraft/panel.replay"
$files = @("$aircraft/aircraft.cfg", "$panelDir/panel.cfg", "$panelDir/testpilot.wasm")
$outputs = @($marker, "$destination\manifest.json", "$destination\layout.json")
foreach ($file in $files) { $outputs += Join-Path $destination $file }
if (-not $SkipExampleFiles) {
    if (-not $env:LOCALAPPDATA) { throw "Set LOCALAPPDATA or use -SkipExampleFiles." }
    $work = "$env:LOCALAPPDATA\Packages\Microsoft.FlightSimulator_8wekyb3d8bbwe\LocalState\packages\$name\work"
    $examples = Get-Item -LiteralPath "$repo\example\replayer_config.toml", "$repo\example\scenario.csv"
    foreach ($example in $examples) { $outputs += Join-Path $work $example.Name }
}

# Direct writes must not follow links into the base aircraft or other packages.
foreach ($output in $outputs) {
    $path = [IO.Path]::GetFullPath($output)
    if ([IO.Directory]::Exists($path)) { throw "Expected a file, found a directory: $path" }
    while ($path -and $path -ne $base.Parent.FullName) {
        if ($path -eq $base.FullName -or $base.Target -contains $path -or
            (Get-Item -LiteralPath $path -Force -ErrorAction Ignore).LinkType) {
            throw "Refusing to write through a link or into the standard A32NX package: $path"
        }
        $path = [IO.Path]::GetDirectoryName($path)
    }
}
if ((Test-Path -LiteralPath $destination) -and (Get-ChildItem -LiteralPath $destination -Force)) {
    if (-not (Test-Path -LiteralPath $marker -PathType Leaf) -or
        ([IO.File]::ReadAllText($marker) | ConvertFrom-Json).installer -ne $name) {
        throw "Refusing to overwrite an unowned package: $destination"
    }
}

Push-Location -LiteralPath $repo
try {
    & .\scripts\dev-env\run.cmd ./scripts/build-wasm.sh
    if ($LASTEXITCODE -ne 0) { throw "WASM build failed with exit code $LASTEXITCODE." }
} finally { Pop-Location }
$wasm = Get-Item -LiteralPath "$repo\target\wasm32-wasip1\release\testpilot-msfs.wasm"

[void][IO.Directory]::CreateDirectory("$destination/$panelDir")
Write-PackageJson $marker @{ installer = $name }
[IO.File]::WriteAllText("$destination/$aircraft/aircraft.cfg", @'
[VERSION]
major = 1
minor = 0

[VARIATION]
base_container = "..\FlyByWire_A320_NEO"

[FLTSIM.0]
title = "TestPilot A32NX Replay"
model = ""
panel = "replay"
sound = ""
texture = ""
ui_manufacturer = "FlyByWire Simulations"
ui_type = "A32NX Replay"
ui_variation = "TestPilot"
ui_typerole = "Commercial Airliner"
ui_createdby = "TestPilot / FlyByWire Simulations"
description = "Replay wind testing. Calm airflow whenever replay is idle or stopped."
isAirTraffic = 0
canBeUsedByAITraffic = 0
isUserSelectable = 1

'@)
[IO.File]::WriteAllText("$destination/$panelDir/panel.cfg", @"
[VARIATION]
override_base_container = 0

[VCockpit$next]
size_mm = 0,0
pixel_size = 0,0
texture = NO_TEXTURE
background_color = 0,0,0
htmlgauge00 = WasmInstrument/WasmInstrument.html?wasm_module=testpilot.wasm&wasm_gauge=testpilot,0,0,1,1

"@)
Copy-Item -LiteralPath $wasm.FullName -Destination "$destination/$panelDir/testpilot.wasm"

$size = 0L
$content = foreach ($file in $files) {
    $item = Get-Item -LiteralPath "$destination/$file"
    $size += $item.Length
    @{ path = $file; size = $item.Length; date = $item.LastWriteTimeUtc.ToFileTimeUtc() }
}
Write-PackageJson "$destination\layout.json" @{ content = $content }
Write-PackageJson "$destination\manifest.json" @{
    dependencies = @(@{ name = $base.Name; package_version = $manifest.package_version })
    content_type = "AIRCRAFT"
    title = "TestPilot A32NX Replay"
    manufacturer = "Airbus"
    creator = "TestPilot"
    package_version = "0.1.0"
    minimum_game_version = $minimum.ToString()
    total_package_size = $size.ToString("D20")
}
if (-not $SkipExampleFiles) {
    [void][IO.Directory]::CreateDirectory($work)
    $examples | Copy-Item -Destination $work
    Write-Output "Work: $work"
}
Write-Output "Installed $destination. Select A32NX Replay / TestPilot. Rerun after updating A32NX."
