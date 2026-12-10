$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskCore = Join-Path $taskRoot 'FOC_Core'
$taskExe = Join-Path $PSScriptRoot 'pwm_voltage.exe'
& gcc -std=c99 -O0 ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskCore 'include')) (Join-Path $PSScriptRoot 'pwm_voltage.c') (Join-Path $taskCore 'src\L2_Core\Control\foc_ctrl_actuation.c') (Join-Path $taskCore 'src\L3_Hal\foc_svpwm.c') (Join-Path $taskCore 'src\L3_Hal\foc_math_transforms.c') -lm -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'PWM voltage check build failed' }
& $taskExe
if ($LASTEXITCODE -ne 0) { throw 'PWM reconstructed voltage check failed' }
