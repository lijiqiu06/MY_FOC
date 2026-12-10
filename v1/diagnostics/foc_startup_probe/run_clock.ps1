$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskPlatform = Get-Content -LiteralPath (Join-Path $taskRoot 'APP\foc_platform_api.c') -Raw
$taskCounterFunctions = @()
foreach ($taskSignature in @('void FOC_Platform_EnableCycleCounter\(void\)', 'uint32_t FOC_Platform_ReadCycleCounter\(void\)')) {
    $taskMatch = [regex]::Match($taskPlatform, '(?ms)^' + $taskSignature + '\s*\{.*?^\}')
    if (!$taskMatch.Success) { throw 'Platform counter function not found' }
    $taskCounterFunctions += $taskMatch.Value
}
Set-Content -LiteralPath (Join-Path $PSScriptRoot 'platform_counter.inc') -Value ($taskCounterFunctions -join "`n") -Encoding ascii
$taskExe = Join-Path $PSScriptRoot 'clock_continuity.exe'
& gcc -std=c99 -Wno-pointer-to-int-cast ('-I' + (Join-Path $taskRoot 'tests\as5047_dma')) ('-I' + (Join-Path $taskRoot 'BSP')) ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskRoot 'FOC_Core\include')) (Join-Path $PSScriptRoot 'clock_continuity.c') (Join-Path $taskRoot 'FOC_Core\src\L2_Core\Runtime\foc_task_scheduler.c') -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Clock diagnostic build failed' }
& $taskExe
if ($LASTEXITCODE -ne 0) { throw 'First scheduler tick invalidated a fresh encoder sample' }
