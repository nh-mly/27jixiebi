param(
    [string]$ToolBin = $env:ARM_GCC_BIN,
    [string]$Make = "mingw32-make.exe",
    [switch]$CheckOnly
)
$ErrorActionPreference = "Stop"
$fallbackToolBin = 'D:\tools\arm-gnu-14.2\bin'
$fallbackMake = 'C:\msys64\ucrt64\bin\mingw32-make.exe'
if (!$ToolBin -or !(Test-Path (Join-Path $ToolBin 'arm-none-eabi-gcc.exe'))) {
    $gcc = Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue
    if ($gcc) { $ToolBin = Split-Path $gcc.Source }
    elseif (Test-Path (Join-Path $fallbackToolBin 'arm-none-eabi-gcc.exe')) { $ToolBin = $fallbackToolBin }
}
if (!$ToolBin -or !(Test-Path (Join-Path $ToolBin 'arm-none-eabi-gcc.exe'))) {
    throw "arm-none-eabi-gcc.exe not found. Set ARM_GCC_BIN or pass -ToolBin."
}
if (!(Get-Command $Make -ErrorAction SilentlyContinue) -and (Test-Path $fallbackMake)) {
    $Make = $fallbackMake
}
$makeCommand = Get-Command $Make -CommandType Application -ErrorAction Stop
$Make = $makeCommand.Source
if ($CheckOnly) {
    & (Join-Path $ToolBin 'arm-none-eabi-gcc.exe') --version
    if ($LASTEXITCODE) { throw "ARM GCC check failed." }
    & $Make --version
    if ($LASTEXITCODE) { throw "Make check failed." }
    Write-Output "Build tools OK. No firmware was compiled or flashed."
    return
}
$oldPath, $oldTmp, $oldTemp, $oldDir = $env:PATH, $env:TMP, $env:TEMP, $env:TMPDIR
Push-Location $PSScriptRoot
try {
    $env:PATH = "$ToolBin;$env:PATH"
    Get-Command arm-none-eabi-gcc.exe -ErrorAction Stop | Out-Null
    New-Item -ItemType Directory -Path build -Force | Out-Null
    $env:TMP = $env:TEMP = $env:TMPDIR = (Resolve-Path build).Path
    & $Make -j4 all
    if ($LASTEXITCODE) { throw "Firmware build failed." }
} finally {
    $env:PATH, $env:TMP, $env:TEMP, $env:TMPDIR = $oldPath, $oldTmp, $oldTemp, $oldDir
    Pop-Location
}
