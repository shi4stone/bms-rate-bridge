$ErrorActionPreference = 'Stop'
$compiler = "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
& $compiler /nologo /target:winexe /platform:x64 /optimize+ /codepage:65001 "/out:$PSScriptRoot\..\BmsRateBridge-v5.4.exe" "$PSScriptRoot\Core.cs" "$PSScriptRoot\Channels.cs" "$PSScriptRoot\App.cs" "$PSScriptRoot\Handling.cs" "$PSScriptRoot\Allocation.cs" "$PSScriptRoot\MotionMix.cs" "$PSScriptRoot\Timing.cs"
if ($LASTEXITCODE) {throw 'Build failed'}
