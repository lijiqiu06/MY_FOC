$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskCore = Join-Path $taskRoot 'FOC_Core'
$taskExe = Join-Path $PSScriptRoot 'd_axis.exe'
& gcc -std=c99 -O0 ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskCore 'include')) (Join-Path $PSScriptRoot 'd_axis.c') (Join-Path $taskCore 'src\L2_Core\Control\foc_ctrl_current_loop.c') (Join-Path $taskCore 'src\L3_Hal\foc_math_transforms.c') -lm -o $taskExe
if ($LASTEXITCODE -ne 0) { throw 'D-axis coupling probe build failed' }
& $taskExe
if ($LASTEXITCODE -ne 0) { throw 'D-axis coupling control check failed' }
