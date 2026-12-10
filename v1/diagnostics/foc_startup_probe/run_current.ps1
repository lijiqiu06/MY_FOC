$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
foreach ($taskMode in @(0, 1, 2)) {
    $taskExe = Join-Path $PSScriptRoot ('current_reference_' + $taskMode + '.exe')
    & gcc -std=c99 -O0 ('-DTEST_CURRENT_MODE=' + $taskMode) ('-I' + (Join-Path $taskRoot 'APP\FOC_Config')) ('-I' + (Join-Path $taskRoot 'FOC_Core\include')) (Join-Path $PSScriptRoot 'current_reference.c') (Join-Path $taskRoot 'FOC_Core\src\L3_Hal\foc_math_transforms.c') -lm -o $taskExe
    if ($LASTEXITCODE -ne 0) { throw ('Current reference build failed: ' + $taskMode) }
    & $taskExe
    if ($LASTEXITCODE -ne 0) { throw ('Current reference check failed: ' + $taskMode) }
}
