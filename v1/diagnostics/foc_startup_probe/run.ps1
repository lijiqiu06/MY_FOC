$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskCore = Join-Path $taskRoot 'FOC_Core'
$taskExe = Join-Path $PSScriptRoot 'probe.exe'
$taskAppSource = Join-Path $taskCore 'src\L1_Orchestration\foc_app.c'
$taskEmptyPlatform = Join-Path $taskCore 'src\foc_platform_api_empty.c'
$taskSources = @(Get-ChildItem -LiteralPath (Join-Path $taskCore 'src') -Filter '*.c' -Recurse |
    Where-Object { $_.FullName -ne $taskAppSource -and $_.FullName -ne $taskEmptyPlatform } |
    ForEach-Object { $_.FullName })
& gcc -std=c99 -O0 ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskCore 'include')) (Join-Path $PSScriptRoot 'probe.c') @taskSources -lm -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Diagnostic build failed' }
$taskScenarios = @('stationary', 'following', 'encoder-fault', 'preemption', 'speed-report', 'drive-report', 'speed-antiwindup')
foreach ($taskScenario in $taskScenarios) {
    & $taskExe $taskScenario
    if ($LASTEXITCODE -ne 0) { throw ('Diagnostic failed: ' + $taskScenario) }
}
Write-Output 'PASS: 7 restored-version scenarios; symmetric speed anti-windup, Iq 3 A and speed Ki 0'
