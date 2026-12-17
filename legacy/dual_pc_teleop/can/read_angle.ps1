# Select a compatible interpreter without changing PATH or installing packages.
# Example: .\can\read_angle.ps1 --motor 0 --query --duration 5
# No param block: forward all CLI tokens unchanged through $args.
$readerArguments = @($args)
$ErrorActionPreference = 'Stop'
$candidates = [System.Collections.Generic.List[string]]::new()

foreach ($command in @(Get-Command python.exe,python3.exe -All -ErrorAction SilentlyContinue)) {
    if ($command.CommandType -eq 'Application') {
        $candidates.Add($command.Source)
    }
}

$pythonLauncher = Get-Command py.exe -ErrorAction SilentlyContinue
if ($pythonLauncher) {
    # -0p lists installations only; it does not launch or install Python.
    # Older py launchers print their listing to stderr. Windows PowerShell 5
    # treats this as NativeCommandError under Stop, even with 2>$null.
    $previousErrorPreference = $ErrorActionPreference
    try {
        $ErrorActionPreference = 'Continue'
        $installedPythons = @(& $pythonLauncher.Source -0p 2>&1)
    } finally {
        $ErrorActionPreference = $previousErrorPreference
    }
    foreach ($line in $installedPythons) {
        if ($line -match '([A-Za-z]:\\.*python(?:3)?\.exe)\s*$') {
            $candidates.Add($Matches[1])
        }
    }
}

foreach ($prefix in @($env:CONDA_PREFIX, $env:VIRTUAL_ENV)) {
    if ($prefix) { $candidates.Add((Join-Path $prefix 'python.exe')) }
}
# Common Conda locations, including the drive holding this checkout.
foreach ($base in @([System.IO.Path]::GetPathRoot($PSScriptRoot), $env:USERPROFILE, $env:ProgramData)) {
    if ($base) {
        foreach ($folder in @('Anaconda3', 'Miniconda3')) {
            $candidates.Add((Join-Path $base "$folder\python.exe"))
        }
    }
}

$selectedPython = $null
foreach ($candidate in @($candidates | Select-Object -Unique)) {
    if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) { continue }
    try {
        # No embedded quotes: Windows PowerShell 5 otherwise strips them
        # while forwarding the -c argument to native executables.
        & $candidate -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) and sys.maxsize > 2**32 else 10)' 2>$null
        if ($LASTEXITCODE -eq 0) {
            $selectedPython = $candidate
            break
        }
    } catch {
        continue
    }
}

if (-not $selectedPython) {
    [Console]::Error.WriteLine('No Python >=3.10 (64-bit) found. Install/select a compatible interpreter and run read_angle.py with its full path.')
    exit 2
}

Write-Host "Python: $selectedPython"
& $selectedPython (Join-Path $PSScriptRoot 'read_angle.py') @readerArguments
exit $LASTEXITCODE
