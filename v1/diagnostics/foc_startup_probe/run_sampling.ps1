$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskExe = Join-Path $PSScriptRoot 'sampling_trigger.exe'
& gcc -std=c99 -O0 -ffunction-sections -fdata-sections '-Wl,--gc-sections' ('-I' + (Join-Path $PSScriptRoot 'timer_sampling')) ('-I' + (Join-Path $taskRoot 'BSP')) ('-I' + (Join-Path $taskRoot 'Firmware\GD32F30x_standard_peripheral\Include')) ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskRoot 'FOC_Core\include')) (Join-Path $PSScriptRoot 'sampling_trigger.c') (Join-Path $taskRoot 'BSP\bsp_tim.c') -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'Sampling timing probe build failed' }
& $taskExe
if ($LASTEXITCODE -ne 0) { throw 'ADC sampling window check failed' }
