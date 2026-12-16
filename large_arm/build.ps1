param([string]$ToolBin = $env:ARM_GCC_BIN, [string]$Make = "mingw32-make.exe")
$ErrorActionPreference = "Stop"
$oldPath, $oldTmp, $oldTemp, $oldDir = $env:PATH, $env:TMP, $env:TEMP, $env:TMPDIR
Push-Location $PSScriptRoot
try {
    if ($ToolBin) { $env:PATH = "$ToolBin;$env:PATH" }
    Get-Command arm-none-eabi-gcc.exe -ErrorAction Stop | Out-Null
    New-Item -ItemType Directory -Path build -Force | Out-Null
    $env:TMP = $env:TEMP = $env:TMPDIR = (Resolve-Path build).Path
    & $Make -j4 all
    if ($LASTEXITCODE) { throw "Firmware build failed." }
} finally {
    $env:PATH, $env:TMP, $env:TEMP, $env:TMPDIR = $oldPath, $oldTmp, $oldTemp, $oldDir
    Pop-Location
}
