param([ValidateSet(0,1)][int]$StartupCurrentBypass = 0)
$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskExe = Join-Path $PSScriptRoot 'board_safety.exe'
$taskPlatform = Get-Content -LiteralPath (Join-Path $taskRoot 'APP\foc_platform_api.c') -Raw
$taskFunctions=@()
foreach ($taskName in @('FOC_Platform_DutyToPermille','FOC_Platform_ReadVbusVoltage','FOC_Platform_PWMStart','FOC_Platform_PWMDisable','FOC_Platform_SafetyTrip','FOC_Platform_SafetyFault','FOC_Platform_EnterCritical','FOC_Platform_ExitCritical','FOC_Platform_PWMSetDutyCycleTripleFloat')) {
    $taskMatch=[regex]::Match($taskPlatform,'(?ms)^(?:static )?\w+ '+$taskName+'\([^)]*\)\s*\{.*?(?:^\}|(?<=;) \})')
    if (!$taskMatch.Success) { throw ('Actual platform function not found: '+$taskName) }
    $taskFunctions += $taskMatch.Value
}
$taskFunctions | Set-Content -LiteralPath (Join-Path $PSScriptRoot 'platform_safety.inc') -Encoding ascii
$taskTimer = Get-Content -LiteralPath (Join-Path $taskRoot 'BSP\bsp_tim.c') -Raw
$taskTimerFunctions=@()
foreach ($taskName in @('BSP_TIM_DutyToCompare','BSP_TIM_PWM_SetCompare3','BSP_TIM_PWM_SetDuty3')) {
    $taskMatch=[regex]::Match($taskTimer,'(?ms)^(?:static )?\w+ '+$taskName+'\([^)]*\)\s*\{.*?^\}')
    if (!$taskMatch.Success) { throw ('Actual timer function not found: '+$taskName) }
    $taskTimerFunctions += $taskMatch.Value
}
$taskTimerFunctions | Set-Content -LiteralPath (Join-Path $PSScriptRoot 'timer_write.inc') -Encoding ascii
& gcc -std=c99 -O0 ('-DFOC_DEBUG_BYPASS_STARTUP_CURRENT_GUARD=' + $StartupCurrentBypass) ('-I' + (Join-Path $taskRoot 'BSP')) ('-I' + (Join-Path $taskRoot 'Firmware\GD32F30x_standard_peripheral\Include')) ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskRoot 'FOC_Core\include')) (Join-Path $PSScriptRoot 'board_safety.c') -lm -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Board guard diagnostic build failed' }
$taskCases = @('stopped-trace','startup-low-first','startup-low-overcurrent','startup-low-adc-lost','startup-resync-trace','sound','sound-preload-low-L','neutral-no-windup','zero-lost','zero-offset','peak','calibration-peak','rail','stale','heartbeat','platform-gate','platform-vbus-cache','sound-vbus-over')
if ($StartupCurrentBypass) {
    $taskCases = @('startup-debug','startup-low-adc-lost','zero-lost','zero-offset','peak','rail','stale','heartbeat','platform-gate','platform-vbus-cache','sound-vbus-over')
}
$taskCases += @('startup-vbus-rail','startup-vbus-timeout','startup-vbus-error')
foreach ($taskCase in $taskCases) {
    & $taskExe $taskCase
    if ($LASTEXITCODE -ne 0) { throw ('Board guard check failed: ' + $taskCase) }
}
