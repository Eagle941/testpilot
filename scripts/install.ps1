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

function Get-WorkDirectory($CommunityPath, $ReplayName) {
    # Identify which simulator uses the supplied Community directory, then derive its replay work folder.
    if (-not $env:LOCALAPPDATA) { throw "Set LOCALAPPDATA or use -SkipExampleFiles." }
    # Some Appx versions cannot load directly in PowerShell 7.
    if ($PSVersionTable.PSEdition -eq 'Core' -and
        -not (Get-Command Get-AppxPackage -ErrorAction SilentlyContinue)) {
        Import-Module Appx -UseWindowsPowerShell -ErrorAction Stop
    }

    $community = [IO.Path]::GetFullPath($CommunityPath).TrimEnd('\', '/')
    $workDirectories = @()
    $diagnostics = @()
    # Windows supplies the current user's package family names, including the publisher suffix.
    # MSFS 2024 accepts both Community folders; this MSFS 2020 gauge uses its legacy WASM data store.
    foreach ($simulator in @(
        @{ Name = 'Microsoft.FlightSimulator'; CommunityFolders = @('Community'); Work = 'LocalState\packages' },
        @{ Name = 'Microsoft.Limitless'; CommunityFolders = @('Community', 'Community2024'); Work = 'LocalState\WASM\MSFS2020' }
    )) {
        $packages = @(Get-AppxPackage -Name $simulator.Name -ErrorAction Stop)
        if ($packages.Count -eq 0) {
            $diagnostics += "$($simulator.Name): not registered for the current user"
        }
        foreach ($package in $packages) {
            $dataRoot = Join-Path "$env:LOCALAPPDATA\Packages" $package.PackageFamilyName
            $config = Join-Path $dataRoot 'LocalCache\UserCfg.opt'
            try {
                # UserCfg.opt records custom package locations, independently of the app-data root.
                $entries = @([IO.File]::ReadAllLines($config) -match '^\s*InstalledPackagesPath\b')
                if ($entries.Count -ne 1) {
                    throw 'Expected exactly one InstalledPackagesPath entry.'
                }
                $entry = [regex]::Match($entries[0], '^\s*InstalledPackagesPath\s+"([^"\r\n]+)"\s*$')
                if (-not $entry.Success -or $entry.Groups[1].Value -notmatch '^(?:[A-Za-z]:[\\/]|[\\/]{2})') {
                    throw 'Expected a quoted, absolute InstalledPackagesPath.'
                }
                $configuredCommunities = @(
                    foreach ($folder in $simulator.CommunityFolders) {
                        [IO.Path]::GetFullPath(
                            (Join-Path $entry.Groups[1].Value $folder)
                        ).TrimEnd('\', '/')
                    }
                )
            } catch {
                # Keep checking other installations and retain the reason this candidate was unusable.
                $diagnostics += "${config}: $($_.Exception.Message)"
                continue
            }
            foreach ($configuredCommunity in $configuredCommunities) {
                $diagnostics += "$($simulator.Name): $configuredCommunity (from $config)"
                # Keep the supplied Community path: a linked aircraft may be shared by both simulators.
                if ([string]::Equals($community, $configuredCommunity, [StringComparison]::OrdinalIgnoreCase)) {
                    $workDirectories += Join-Path $dataRoot "$($simulator.Work)\$ReplayName\work"
                }
            }
        }
    }
    # Both simulators can be configured to share a Community directory. Require a unique match
    # before the caller builds the replay package or copies example files into a simulator's work folder.
    if ($workDirectories.Count -ne 1) {
        throw "Cannot determine simulator for Community folder '$community': expected exactly one match, found $($workDirectories.Count). $($diagnostics -join '; ')"
    }
    return $workDirectories[0]
}

function Assert-OutputPaths($Paths, $Container, $Aircraft) {
    # Community and WASM storage containers belong to the simulator and may be relocated by Windows.
    # Reject links below those containers, where replay files could be redirected into another package.
    foreach ($output in $Paths) {
        $path = [IO.Path]::GetFullPath($output)
        if ([IO.Directory]::Exists($path)) { throw "Expected a file, found a directory: $path" }
        while ($path -and $path -ne $Container) {
            if ($path -eq $Aircraft.FullName -or $Aircraft.Target -contains $path -or
                (Get-Item -LiteralPath $path -Force -ErrorAction Ignore).LinkType) {
                throw "Refusing to write through a link or into the standard A32NX package: $path"
            }
            $path = [IO.Path]::GetDirectoryName($path)
        }
    }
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

# Generate a complete panel: MSFS 2024 can omit the extra cockpit section when merging a variation.
$panel = [IO.File]::ReadAllText("$source\panel\panel.cfg")
$sections = @([regex]::Matches($panel, '(?im)^\s*\[VCockpit(\d+)\]') | ForEach-Object { [int]$_.Groups[1].Value })
if ($sections.Count -eq 0 -or (Compare-Object (1..$sections.Count) $sections)) {
    throw "Expected consecutive [VCockpitN] sections starting at 1 in the A32NX panel."
}
$next = ($sections.Count + 1).ToString("D2")
# Bare WASM filenames are relative to panel.cfg. Keep the original modules in their owning package
# by using their VFS paths when moving the panel configuration into the replay aircraft.
$panel = $panel -replace '([?&]wasm_module=)([^&,\s/\\]+\.wasm)(?=[&,])',
    '${1}SimObjects/AirPlanes/FlyByWire_A320_NEO/panel/${2}'

# MSFS layout paths use forward slashes and exclude package metadata.
$aircraft = "SimObjects/AirPlanes/TestPilot_A32NX_Replay"
$panelDir = "$aircraft/panel.replay"
$files = @("$aircraft/aircraft.cfg", "$panelDir/panel.cfg", "$panelDir/testpilot.wasm")
$packageOutputs = @($marker, "$destination\manifest.json", "$destination\layout.json")
foreach ($file in $files) { $packageOutputs += Join-Path $destination $file }
Assert-OutputPaths $packageOutputs $base.Parent.FullName $base
if (-not $SkipExampleFiles) {
    $work = Get-WorkDirectory $base.Parent.FullName $name
    $examples = Get-Item -LiteralPath "$repo\example\replayer_config.toml", "$repo\example\scenario.csv"
    # The work path is <simulator storage>/<replay package>/work; protect the package subtree.
    $workContainer = Split-Path -Parent (Split-Path -Parent $work)
    $exampleOutputs = foreach ($example in $examples) { Join-Path $work $example.Name }
    Assert-OutputPaths $exampleOutputs $workContainer $base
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
override_base_container = 1

$panel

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
Write-Output "Installed $destination. Select A32NX Replay / TestPilot."
