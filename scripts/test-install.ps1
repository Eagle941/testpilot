$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$testRoot = (New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) "testpilot-installer-$([guid]::NewGuid())")).FullName
$originalLocalAppData = $env:LOCALAPPDATA
$passed = 0
$discoveryFixture = [pscustomobject]@{ Packages = @(); Queries = @(); Unavailable = $false }

# Fake only Windows package discovery and the Docker build. All installer file I/O is real.
function Get-AppxPackage {
    [CmdletBinding()]
    param([string] $Name)
    $discoveryFixture.Queries += $Name
    if ($discoveryFixture.Unavailable) { throw 'Appx query unavailable in fixture.' }
    $discoveryFixture.Packages | Where-Object { $_.Name -eq $Name }
}

function New-InstallCase($CaseName, $CommunityFolder = 'Community') {
    $root = Join-Path $testRoot $CaseName
    $packages = "$root\Custom Packages"
    $base = "$packages\$CommunityFolder\flybywire-aircraft-a320-neo"
    $plane = "$base\SimObjects\AirPlanes\FlyByWire_A320_NEO"
    New-Item -ItemType Directory -Path "$plane\panel", "$root\scripts\dev-env", "$root\target\wasm32-wasip1\release" | Out-Null
    Copy-Item -LiteralPath "$repo\scripts\install.ps1" -Destination "$root\scripts"
    Copy-Item -LiteralPath "$repo\example" -Destination $root -Recurse
    '@echo test>target\wasm32-wasip1\release\testpilot-msfs.wasm' | Set-Content "$root\scripts\dev-env\run.cmd" -Encoding Ascii
    '{"package_version":"0.14.0","minimum_game_version":"1.39.0.0"}' | Set-Content "$base\manifest.json"
    '[FLTSIM.0]' | Set-Content "$plane\aircraft.cfg"
    $panel = @'
; Base panel content must survive installation.
[Color]
Day = 255,255,255

[VCockpit01]
size_mm = 768,768
htmlgauge00 = A32NX/PFD/pfd.html?Index=1,0,0,768,768

[VCockpit02]
size_mm = 0,0
texture = NO_TEXTURE
htmlgauge00 = WasmInstrument/WasmInstrument.html?wasm_module=systems.wasm&wasm_gauge=systems,0,0,1,1
htmlgauge01 = WasmInstrument/WasmInstrument.html?wasm_module=fbw.wasm&wasm_gauge=fbw,0,0,1,1
htmlgauge02 = WasmInstrument/WasmInstrument.html?wasm_module=Other/Existing.wasm&wasm_gauge=external,0,0,1,1

[VPainting01]
texture = $RegistrationNumber
painting00 = A32NX_Registration/Registration.html,0,0,2048,512
'@
    [IO.File]::WriteAllText("$plane\panel\panel.cfg", $panel)
    $env:LOCALAPPDATA = "$root\Local"
    $discoveryFixture.Packages = @()
    $discoveryFixture.Queries = @()
    $discoveryFixture.Unavailable = $false
    return @{
        Name = $CaseName; Root = $root; Packages = $packages; Base = $base; Plane = $plane
        Panel = $panel; NextCockpit = '[VCockpit03]'
        Installer = "$root\scripts\install.ps1"
        Replay = "$packages\$CommunityFolder\testpilot-a32nx-replay"
    }
}

function Add-Simulator($Version, $PackagesPath) {
    $identity, $workPrefix = if ($Version -eq 2020) {
        'Microsoft.FlightSimulator', 'LocalState\packages'
    } else {
        'Microsoft.Limitless', 'LocalState\WASM\MSFS2020'
    }
    # A different publisher suffix proves that the installer uses the returned family name.
    $family = "${identity}_testpublisher"
    $discoveryFixture.Packages += [pscustomobject]@{ Name = $identity; PackageFamilyName = $family }
    $dataRoot = "$env:LOCALAPPDATA\Packages\$family"
    New-Item -ItemType Directory -Path "$dataRoot\LocalCache" | Out-Null
    $config = "$dataRoot\LocalCache\UserCfg.opt"
    ('InstalledPackagesPath "{0}"' -f $PackagesPath) | Set-Content -LiteralPath $config
    return @{
        Config = $config; LocalState = "$dataRoot\LocalState"
        Work = "$dataRoot\$workPrefix\testpilot-a32nx-replay\work"
    }
}

function Assert-Installed($Case, $Work, $PackagePath = $Case.Base) {
    $output = @(& $Case.Installer $PackagePath)
    if ($output -notcontains "Work: $Work") { throw "Wrong reported work folder: $output" }
    foreach ($file in 'scenario.csv', 'replayer_config.toml') {
        if ([IO.File]::ReadAllText("$Work\$file") -cne [IO.File]::ReadAllText("$repo\example\$file")) {
            throw "Wrong example contents: $Work\$file"
        }
    }
    $layout = Get-Content "$($Case.Replay)\layout.json" -Raw | ConvertFrom-Json
    $manifest = Get-Content "$($Case.Replay)\manifest.json" -Raw | ConvertFrom-Json
    if ($layout.content.Count -ne 3 -or $manifest.dependencies[0].package_version -ne '0.14.0') {
        throw 'Invalid package metadata'
    }
    if ([IO.File]::ReadAllText("$($Case.Plane)\panel\panel.cfg") -cne $Case.Panel) { throw 'Modified base panel' }
    $panel = "$($Case.Replay)\SimObjects\AirPlanes\TestPilot_A32NX_Replay\panel.replay"
    $panelText = [IO.File]::ReadAllText("$panel\panel.cfg")
    foreach ($expected in @(
        'override_base_container = 1', '[Color]', 'Day = 255,255,255', '[VCockpit01]', '[VCockpit02]',
        $Case.NextCockpit, '[VPainting01]', 'texture = $RegistrationNumber',
        'A32NX/PFD/pfd.html?Index=1,0,0,768,768',
        'A32NX_Registration/Registration.html,0,0,2048,512',
        'wasm_module=SimObjects/AirPlanes/FlyByWire_A320_NEO/panel/systems.wasm&wasm_gauge=systems',
        'wasm_module=SimObjects/AirPlanes/FlyByWire_A320_NEO/panel/fbw.wasm&wasm_gauge=fbw',
        'wasm_module=Other/Existing.wasm&wasm_gauge=external',
        'wasm_module=testpilot.wasm&wasm_gauge=testpilot'
    )) {
        if (-not $panelText.Contains($expected)) { throw "Missing replay panel content: $expected" }
    }
    if ([regex]::Matches($panelText, 'wasm_module=testpilot\.wasm').Count -ne 1) { throw 'Duplicate replay gauge' }
    if ((Get-Content "$panel\testpilot.wasm") -ne 'test') { throw 'Wrong WASM' }
    $script:passed++
    Write-Output "PASS $($Case.Name)"
}

function Assert-Rejected($Case, $MessagePattern) {
    $before = @(Get-ChildItem -LiteralPath $Case.Root -File -Recurse | Get-FileHash | ForEach-Object { "$($_.Path):$($_.Hash)" })
    $message = $null
    try { & $Case.Installer $Case.Base | Out-Null } catch { $message = $_.Exception.Message }
    if (-not $message -or $message -notmatch $MessagePattern) {
        throw "Expected rejection matching '$MessagePattern', got '$message'."
    }
    $after = @(Get-ChildItem -LiteralPath $Case.Root -File -Recurse | Get-FileHash | ForEach-Object { "$($_.Path):$($_.Hash)" })
    if (Compare-Object $before $after) { throw 'Rejected install built the gauge or changed files.' }
    $script:passed++
    Write-Output "PASS $($Case.Name)"
}

try {
    $case = New-InstallCase 'panel-refreshed-after-aircraft-update'
    $selected = Add-Simulator 2024 $case.Packages
    & $case.Installer $case.Base | Out-Null
    $case.Panel += "`r`n[VCockpit03]`r`nhtmlgauge00 = A32NX/New/display.html,0,0,1,1`r`n"
    $case.NextCockpit = '[VCockpit04]'
    [IO.File]::WriteAllText("$($case.Plane)\panel\panel.cfg", $case.Panel)
    Assert-Installed $case $selected.Work
    $updatedPanel = [IO.File]::ReadAllText("$($case.Replay)\SimObjects\AirPlanes\TestPilot_A32NX_Replay\panel.replay\panel.cfg")
    if (-not $updatedPanel.Contains('A32NX/New/display.html')) { throw 'Retained stale base panel on update' }

    foreach ($panelText in '[VCockpit02]', "[VCockpit01]`n[VCockpit01]") {
        $case = New-InstallCase "invalid-panel-$passed"
        [IO.File]::WriteAllText("$($case.Plane)\panel\panel.cfg", $panelText)
        Assert-Rejected $case 'Expected consecutive'
    }

    foreach ($version in 2020, 2024) {
        foreach ($both in $false, $true) {
            $case = New-InstallCase "select-$version-both-$both"
            $selected = Add-Simulator $version $case.Packages
            if ($both) {
                $otherVersion = if ($version -eq 2020) { 2024 } else { 2020 }
                $other = Add-Simulator $otherVersion "$($case.Root)\Other Packages"
            }
            Assert-Installed $case $selected.Work
            if ($both -and (Test-Path -LiteralPath $other.Work)) { throw 'Wrote to the other simulator.' }
        }
    }

    foreach ($both in $false, $true) {
        $case = New-InstallCase "community2024-both-$both" 'Community2024'
        $selected = Add-Simulator 2024 $case.Packages
        if ($both) { $other = Add-Simulator 2020 "$($case.Root)\Other Packages" }
        Assert-Installed $case $selected.Work
        if ($both -and (Test-Path -LiteralPath $other.Work)) { throw 'Wrote to the other simulator.' }
    }

    $case = New-InstallCase 'community2024-shared-packages-root' 'Community2024'
    $selected = Add-Simulator 2024 $case.Packages
    $other = Add-Simulator 2020 $case.Packages
    Assert-Installed $case $selected.Work
    if (Test-Path -LiteralPath $other.Work) { throw 'Wrote to MSFS 2020 for Community2024.' }

    $case = New-InstallCase 'community2024-not-supported-by-2020' 'Community2024'
    $other = Add-Simulator 2020 $case.Packages
    Assert-Rejected $case 'found 0'

    foreach ($folder in 'Community2024-backup', 'Official2024') {
        $case = New-InstallCase "unsupported-$folder" $folder
        $selected = Add-Simulator 2024 $case.Packages
        Assert-Rejected $case 'found 0'
    }

    $case = New-InstallCase 'linked-aircraft-in-community2024'
    $other = Add-Simulator 2020 $case.Packages
    $aircraftSource = $case.Base
    $case.Packages = "$($case.Root)\Linked Packages"
    $case.Base = "$($case.Packages)\Community2024\flybywire-aircraft-a320-neo"
    $case.Replay = "$($case.Packages)\Community2024\testpilot-a32nx-replay"
    $selected = Add-Simulator 2024 $case.Packages
    New-Item -ItemType Directory -Path (Split-Path -Parent $case.Base) | Out-Null
    New-Item -ItemType Junction -Path $case.Base -Target $aircraftSource | Out-Null
    try {
        Assert-Installed $case $selected.Work
        if (Test-Path -LiteralPath $other.Work) { throw 'Selected the simulator from the aircraft link target.' }
    } finally { [IO.Directory]::Delete($case.Base) }

    $case = New-InstallCase 'normalised-paths'
    $configuredPath = ($case.Packages.ToUpperInvariant() + '\..\Custom Packages\.\').Replace('\', '/')
    $selected = Add-Simulator 2020 $configuredPath
    Push-Location -LiteralPath $case.Root
    try { Assert-Installed $case $selected.Work '.\Custom Packages\Community\flybywire-aircraft-a320-neo\' } finally { Pop-Location }

    # An update must not query Windows or replace operator files when examples are skipped.
    'custom scenario' | Set-Content "$($selected.Work)\scenario.csv"
    'custom config' | Set-Content "$($selected.Work)\replayer_config.toml"
    $discoveryFixture.Unavailable = $true
    $discoveryFixture.Queries = @()
    & $case.Installer $case.Base -SkipExampleFiles | Out-Null
    if ($discoveryFixture.Queries.Count -ne 0 -or (Get-Content "$($selected.Work)\scenario.csv") -ne 'custom scenario' -or
        (Get-Content "$($selected.Work)\replayer_config.toml") -ne 'custom config') { throw 'SkipExampleFiles did not preserve the update contract.' }
    $passed++
    Write-Output 'PASS update-without-discovery'

    $case = New-InstallCase 'skip-without-registration-or-localappdata'
    $env:LOCALAPPDATA = $null
    $discoveryFixture.Unavailable = $true
    & $case.Installer $case.Base -SkipExampleFiles | Out-Null
    if ($discoveryFixture.Queries.Count -ne 0 -or -not (Test-Path "$($case.Replay)\manifest.json")) { throw 'SkipExampleFiles required simulator discovery.' }
    $passed++
    Write-Output "PASS $($case.Name)"

    $case = New-InstallCase 'missing-registration'
    Assert-Rejected $case 'not registered for the current user'

    $case = New-InstallCase 'missing-localappdata'
    $env:LOCALAPPDATA = $null
    Assert-Rejected $case 'Set LOCALAPPDATA'

    $case = New-InstallCase 'unavailable-appx'
    $discoveryFixture.Unavailable = $true
    Assert-Rejected $case 'Appx query unavailable'

    $case = New-InstallCase 'missing-config'
    $selected = Add-Simulator 2020 $case.Packages
    Remove-Item -LiteralPath $selected.Config
    Assert-Rejected $case 'UserCfg\.opt'

    foreach ($entry in @(
        @{ Name = 'missing-entry'; Text = 'Version 1'; Error = 'exactly one InstalledPackagesPath' },
        @{ Name = 'unquoted-entry'; Text = 'InstalledPackagesPath C:\Packages'; Error = 'quoted, absolute' },
        @{ Name = 'relative-entry'; Text = 'InstalledPackagesPath "Custom Packages"'; Error = 'quoted, absolute' },
        @{ Name = 'drive-relative-entry'; Text = 'InstalledPackagesPath "C:Packages"'; Error = 'quoted, absolute' },
        @{ Name = 'duplicate-entry'; Text = "InstalledPackagesPath `"C:\One`"`nInstalledPackagesPath `"C:\Two`""; Error = 'exactly one InstalledPackagesPath' }
    )) {
        $case = New-InstallCase $entry.Name
        $selected = Add-Simulator 2020 $case.Packages
        $entry.Text | Set-Content -LiteralPath $selected.Config
        Assert-Rejected $case $entry.Error
    }

    $case = New-InstallCase 'unmatched-community'
    $selected = Add-Simulator 2020 "$($case.Root)\Different Packages"
    Assert-Rejected $case 'found 0.*Different Packages'

    $case = New-InstallCase 'shared-community'
    $selected = Add-Simulator 2020 $case.Packages
    $other = Add-Simulator 2024 $case.Packages
    Assert-Rejected $case 'found 2.*Microsoft.FlightSimulator.*Microsoft.Limitless'

    $case = New-InstallCase 'other-simulator-not-configured'
    $selected = Add-Simulator 2020 $case.Packages
    $other = Add-Simulator 2024 "$($case.Root)\Other Packages"
    Remove-Item -LiteralPath $other.Config
    Assert-Installed $case $selected.Work

    $case = New-InstallCase 'unowned-package'
    $selected = Add-Simulator 2020 $case.Packages
    New-Item -ItemType Directory -Path $case.Replay | Out-Null
    'keep' | Set-Content "$($case.Replay)\existing.txt"
    Assert-Rejected $case 'Refusing to overwrite an unowned package'

    foreach ($version in 2020, 2024) {
        $case = New-InstallCase "relocated-localstate-$version"
        $selected = Add-Simulator $version $case.Packages
        $storage = "$($case.Root)\Relocated Storage"
        New-Item -ItemType Directory -Path $storage | Out-Null
        New-Item -ItemType Junction -Path $selected.LocalState -Target $storage | Out-Null
        try {
            if (Test-Path -LiteralPath $selected.Work) { throw 'Replay data must not exist before the first install.' }
            Assert-Installed $case $selected.Work
        } finally { [IO.Directory]::Delete($selected.LocalState) }
    }

    $case = New-InstallCase 'linked-replay-aircraft'
    $selected = Add-Simulator 2020 $case.Packages
    New-Item -ItemType Junction -Path $case.Replay -Target $case.Base | Out-Null
    try { Assert-Rejected $case 'Refusing to write through a link' } finally { [IO.Directory]::Delete($case.Replay) }

    foreach ($level in 'package', 'work') {
        $case = New-InstallCase "linked-$level-folder"
        $selected = Add-Simulator 2020 $case.Packages
        $link = if ($level -eq 'package') { Split-Path -Parent $selected.Work } else { $selected.Work }
        $protected = "$($case.Root)\Protected"
        New-Item -ItemType Directory -Path $protected, (Split-Path -Parent $link) | Out-Null
        'keep' | Set-Content "$protected\scenario.csv"
        New-Item -ItemType Junction -Path $link -Target $protected | Out-Null
        try { Assert-Rejected $case 'Refusing to write through a link' } finally { [IO.Directory]::Delete($link) }
    }

    Write-Output "Passed $passed installer checks on PowerShell $($PSVersionTable.PSVersion)."
} finally {
    $env:LOCALAPPDATA = $originalLocalAppData
    # Delete only the unique temporary directory created by this test run.
    $cleanupRoot = Get-Item -LiteralPath $testRoot
    if ($cleanupRoot.LinkType -or $cleanupRoot.FullName -ne [IO.Path]::GetFullPath($testRoot)) {
        throw "Refusing to remove unexpected test directory: $testRoot"
    }
    Remove-Item -LiteralPath $cleanupRoot.FullName -Recurse -Force
}
