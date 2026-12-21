param([string]$Replay,[string]$Scratch=[System.IO.Path]::GetTempPath(),[switch]$Cadence)
$ErrorActionPreference = 'Stop'
$compiler = "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
$testDir = Join-Path (Resolve-Path -LiteralPath $Scratch).Path ("BmsBridgeTest_" + [guid]::NewGuid().ToString('N'))
if ($Replay) {$Replay=(Resolve-Path -LiteralPath $Replay).Path}
New-Item -ItemType Directory -Path $testDir | Out-Null
Push-Location -LiteralPath $testDir
try {
    & $compiler /nologo /target:exe /define:OFFLINE /main:Check /platform:x64 /optimize+ /codepage:65001 /out:Test.exe "$PSScriptRoot\Core.cs" "$PSScriptRoot\Channels.cs" "$PSScriptRoot\App.cs" "$PSScriptRoot\Handling.cs" "$PSScriptRoot\Timing.cs" "$PSScriptRoot\Allocation.cs" "$PSScriptRoot\MotionMix.cs" "$PSScriptRoot\Tests.cs" "$PSScriptRoot\HandlingTests.cs" "$PSScriptRoot\AllocationTests.cs" "$PSScriptRoot\StrengthTests.cs"
    if ($LASTEXITCODE) {throw 'Build failed'}
    if ($Replay) { & .\Test.exe $Replay } else { & .\Test.exe }
    if ($LASTEXITCODE) {throw 'Test failed'}
    if ($Cadence) {
        & $compiler /nologo /target:exe /define:OFFLINE /main:Cadence /platform:x64 /optimize+ /codepage:65001 /out:Cadence.exe "$PSScriptRoot\Core.cs" "$PSScriptRoot\Channels.cs" "$PSScriptRoot\App.cs" "$PSScriptRoot\Handling.cs" "$PSScriptRoot\Timing.cs" "$PSScriptRoot\Allocation.cs" "$PSScriptRoot\MotionMix.cs" "$PSScriptRoot\Cadence.cs"
        if ($LASTEXITCODE) {throw 'Cadence build failed'}
        & .\Cadence.exe $testDir
        if ($LASTEXITCODE) {throw 'Cadence test failed'}
        & $compiler /nologo /target:exe /define:OFFLINE /main:PitchWire /platform:x64 /optimize+ /codepage:65001 /out:PitchWire.exe "$PSScriptRoot\Core.cs" "$PSScriptRoot\Channels.cs" "$PSScriptRoot\App.cs" "$PSScriptRoot\Handling.cs" "$PSScriptRoot\Allocation.cs" "$PSScriptRoot\MotionMix.cs" "$PSScriptRoot\Timing.cs" "$PSScriptRoot\PitchWire.cs"
        if ($LASTEXITCODE) {throw 'Pitch capture build failed'}
        & .\PitchWire.exe $testDir
        if ($LASTEXITCODE) {throw 'Pitch capture failed'}
        & .\PitchWire.exe $testDir peaks
        if ($LASTEXITCODE) {throw 'Shared peak capture failed'}
    }
    Write-Output "Test artifacts in $testDir"
} finally {Pop-Location}

