[CmdletBinding()]
param(
    [string]$ProjectRoot,
    [switch]$ResolveOnly
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

try {
    if ([string]::IsNullOrWhiteSpace($ProjectRoot)) {
        $ProjectRoot = Split-Path -Parent $PSScriptRoot
    }

    $projectDirectory = Get-Item -LiteralPath $ProjectRoot
    if (-not $projectDirectory.PSIsContainer) {
        throw "Project root is not a directory: $ProjectRoot"
    }

    $iocFiles = @(Get-ChildItem -LiteralPath $projectDirectory.FullName -Filter '*.ioc' -File | Sort-Object Name)
    if ($iocFiles.Count -eq 0) {
        throw "No .ioc file found in: $($projectDirectory.FullName)"
    }

    if ($iocFiles.Count -eq 1) {
        $iocFile = $iocFiles[0]
    } else {
        if ($ResolveOnly) {
            throw 'Multiple .ioc files found. Run without -ResolveOnly to choose one.'
        }

        for ($index = 0; $index -lt $iocFiles.Count; $index++) {
            Write-Host ('{0}: {1}' -f ($index + 1), $iocFiles[$index].Name)
        }

        do {
            $selection = 0
            $answer = Read-Host 'Select the STM32CubeMX project number'
            $valid = [int]::TryParse($answer, [ref]$selection) -and
                $selection -ge 1 -and $selection -le $iocFiles.Count
        } until ($valid)
        $iocFile = $iocFiles[$selection - 1]
    }

    if ($ResolveOnly) {
        Write-Output $iocFile.FullName
    } else {
        Start-Process -FilePath $iocFile.FullName -WorkingDirectory $projectDirectory.FullName
    }
} catch {
    Write-Error -ErrorRecord $_ -ErrorAction Continue
    exit 1
}
