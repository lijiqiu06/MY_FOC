$ErrorActionPreference = 'Stop'
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskReport = Get-Content -LiteralPath (Join-Path $taskRoot 'Objects\Project.htm') -Raw
$taskStartup = Get-Content -LiteralPath (Join-Path $taskRoot 'Firmware\CMSIS\GD\GD32F30x\Source\ARM\startup_gd32f30x_hd.s') -Raw
$taskAllocation = [regex]::Match($taskStartup, 'Stack_Size\s+EQU\s+0x([0-9a-fA-F]+)')
if (!$taskAllocation.Success) { throw 'Stack allocation not found' }
$taskStackBytes = [Convert]::ToUInt32($taskAllocation.Groups[1].Value, 16)
function Get-TaskCallDepth([string] $taskFunction) {
    $taskBlock = [regex]::Match($taskReport, '(?s)<P><STRONG><a name="\[[^\]]+\]"></a>' + [regex]::Escape($taskFunction) + '</STRONG>.*?(?=<P><STRONG>|\z)')
    $taskDepth = [regex]::Match($taskBlock.Value, 'Max Depth =\s*(\d+)')
    if (!$taskDepth.Success) { throw ('Call depth not found: ' + $taskFunction) }
    return [uint32]$taskDepth.Groups[1].Value
}
$taskThreadBytes = Get-TaskCallDepth 'FOC_App_Loop'
$taskTickBytes = Get-TaskCallDepth 'FOC_App_ControlTrigger'
$taskAdcBytes = Get-TaskCallDepth 'FOC_App_OnPwmUpdateISR'
$taskMainBlock = [regex]::Match($taskReport, '(?s)<P><STRONG><a name="\[[^\]]+\]"></a>main</STRONG>.*?(?=<P><STRONG>|\z)')
$taskMainFrame = [regex]::Match($taskMainBlock.Value, 'Stack size (\d+)')
if (!$taskMainFrame.Success) { throw 'Main caller stack frame not found' }
$taskMainBytes = [uint32]$taskMainFrame.Groups[1].Value
# armlink does not join callback edges or asynchronous interrupt nesting.
# Reserve three extended exception frames plus BSP/scheduler/callback bridges.
$taskNestedBudget = $taskMainBytes + $taskThreadBytes + $taskTickBytes + $taskAdcBytes + 3 * 104 + 128
Write-Output ('stack: allocated={0} nested_budget={1} (main={2}, thread={3}, tick={4}, adc={5})' -f $taskStackBytes, $taskNestedBudget, $taskMainBytes, $taskThreadBytes, $taskTickBytes, $taskAdcBytes)
if ($taskStackBytes -lt $taskNestedBudget) { throw 'Configured stack does not cover the conservative nested-interrupt budget' }
Write-Output 'PASS: configured stack covers the static nesting budget (hardware high-water measurement remains required)'
