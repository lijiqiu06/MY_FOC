$ErrorActionPreference = 'Stop'
& (Join-Path $PSScriptRoot 'run.ps1') *> (Join-Path $PSScriptRoot 'host-safety-baseline.log')
$taskExe = Join-Path $PSScriptRoot 'probe.exe'
$taskLog = Join-Path $PSScriptRoot 'host-safety-regression.log'
$taskCases = @('audit-align','audit-zero-failed','audit-overcurrent','audit-sample-failure','audit-encoder-fast','audit-adc-stopped','audit-stall','audit-stop','audit-windup','audit-vbus-model','audit-cal-overcurrent','audit-vbus-normalization','audit-vbus-failed','audit-NaN','audit-I2t','audit-Iq12-normal','audit-stall-negative','audit-hot-gain','audit-fault-recovery','audit-fault-preemption','audit-windup-negative')
$taskLines = @()
foreach ($taskCase in $taskCases) {
    $taskLines += ('scenario=' + $taskCase)
    $taskLines += & $taskExe $taskCase 2>&1
    if ($LASTEXITCODE -ne 0) {
        $taskLines | Set-Content -LiteralPath $taskLog
        throw ('Required safety regression failed: ' + $taskCase)
    }
}
$taskLines | Set-Content -LiteralPath $taskLog
$taskLines | Where-Object { $_ -match '^(audit:|PASS:)' }
Write-Output ('PASS: all {0} required safety cases plus 8 baseline cases' -f $taskCases.Count)
