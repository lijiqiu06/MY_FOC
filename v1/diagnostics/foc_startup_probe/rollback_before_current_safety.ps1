$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$taskRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$taskPrefix = $taskRoot + [System.IO.Path]::DirectorySeparatorChar
$taskSourceZip = Join-Path $PSScriptRoot 'before-current-safety-fix.zip'
$taskStamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$taskBackupPath = Join-Path $PSScriptRoot ('before-requested-rollback-' + $taskStamp + '.zip')
$taskSource = [System.IO.Compression.ZipFile]::OpenRead($taskSourceZip)
try {
    # Validate every destination before creating the backup or overwriting files.
    $taskRestoreEntries = @($taskSource.Entries | Where-Object { $_.Name })
    foreach ($taskEntry in $taskRestoreEntries) {
        $taskDestination = [System.IO.Path]::GetFullPath((Join-Path $taskRoot $taskEntry.FullName))
        if (!$taskDestination.StartsWith($taskPrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
            throw ('Archive path escapes the workspace: ' + $taskEntry.FullName)
        }
        if ($taskEntry.FullName -notmatch '^(APP/|BSP/|FOC_Core/|Project\.uvprojx$)') {
            throw ('Unexpected rollback scope: ' + $taskEntry.FullName)
        }
        if (!(Test-Path -LiteralPath $taskDestination -PathType Leaf)) {
            throw ('Expected current source file is missing: ' + $taskDestination)
        }
    }
    $taskFiles = @(Get-ChildItem -LiteralPath (Join-Path $taskRoot 'APP'),
        (Join-Path $taskRoot 'BSP'), (Join-Path $taskRoot 'FOC_Core') -File -Recurse)
    $taskFiles += Get-Item -LiteralPath (Join-Path $taskRoot 'Project.uvprojx'),
        (Join-Path $taskRoot 'Objects\Project.axf'),
        (Join-Path $taskRoot 'Firmware\CMSIS\GD\GD32F30x\Source\ARM\startup_gd32f30x_hd.s')
    $taskBackup = [System.IO.Compression.ZipFile]::Open($taskBackupPath, 'Create')
    try {
        foreach ($taskFile in $taskFiles) {
            $taskRelative = [System.IO.Path]::GetRelativePath($taskRoot, $taskFile.FullName).Replace('\', '/')
            [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
                $taskBackup, $taskFile.FullName, $taskRelative) | Out-Null
        }
    } finally { $taskBackup.Dispose() }
    Write-Output ('Saved current version: ' + $taskBackupPath)

    foreach ($taskEntry in $taskRestoreEntries) {
        $taskDestination = [System.IO.Path]::GetFullPath((Join-Path $taskRoot $taskEntry.FullName))
        [System.IO.Compression.ZipFileExtensions]::ExtractToFile($taskEntry, $taskDestination, $true)
    }
    # These two files were introduced by the reverted work and are saved above.
    foreach ($taskRelative in @('BSP\bsp_motor_safety.c', 'BSP\bsp_motor_safety.h')) {
        $taskDeletePath = [System.IO.Path]::GetFullPath((Join-Path $taskRoot $taskRelative))
        if (!$taskDeletePath.StartsWith($taskPrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
            throw ('Removal target escapes workspace: ' + $taskDeletePath)
        }
        if (Test-Path -LiteralPath $taskDeletePath -PathType Leaf) {
            Remove-Item -LiteralPath $taskDeletePath
        }
    }

    $taskVerified = 0
    foreach ($taskEntry in $taskRestoreEntries) {
        $taskHash = [System.Security.Cryptography.SHA256]::Create()
        $taskStream = $taskEntry.Open()
        try { $taskExpected = [Convert]::ToHexString($taskHash.ComputeHash($taskStream)) }
        finally { $taskStream.Dispose(); $taskHash.Dispose() }
        $taskActual = (Get-FileHash -LiteralPath (Join-Path $taskRoot $taskEntry.FullName) -Algorithm SHA256).Hash
        if ($taskActual -ne $taskExpected) { throw ('Restore verification failed: ' + $taskEntry.FullName) }
        ++$taskVerified
    }
    Write-Output ('PASS: restored ' + $taskVerified + ' files exactly match the pre-safety snapshot')
} finally { $taskSource.Dispose() }
