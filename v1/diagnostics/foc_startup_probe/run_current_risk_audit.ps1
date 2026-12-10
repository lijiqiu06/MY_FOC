$ErrorActionPreference = 'Stop'
# Diagnostic only: builds real core code; never flashes or edits firmware.
& (Join-Path $PSScriptRoot 'run.ps1') *> (Join-Path $PSScriptRoot 'host-audit-baseline.log')
$taskExe = Join-Path $PSScriptRoot 'probe.exe'
$taskAuditLog = Join-Path $PSScriptRoot 'host-current-risk-audit.log'
$taskLines = @()
foreach ($taskScenario in @('audit-align', 'audit-zero-failed', 'audit-overcurrent', 'audit-sample-failure', 'audit-encoder-fast', 'audit-adc-stopped', 'audit-stall', 'audit-stop', 'audit-windup', 'audit-vbus-model')) {
    $taskLines += ('scenario=' + $taskScenario)
    $taskOutput = & $taskExe $taskScenario 2>&1
    $taskExit = $LASTEXITCODE
    $taskLines += $taskOutput
    $taskLines += ('safety_check_exit=' + $taskExit)
    if (($taskExit -ne 0) -and ($taskExit -ne 2)) {
        $taskLines | Set-Content -LiteralPath $taskAuditLog
        throw ('Audit harness failed unexpectedly: ' + $taskScenario)
    }
}
$taskLines | Set-Content -LiteralPath $taskAuditLog
$taskLines | Where-Object { $_ -match '^(scenario=|audit:|DEFECT:|safety_check_exit=)' }
