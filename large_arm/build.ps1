param([string]$ToolBin = $env:ARM_GCC_BIN, [string]$Make = "mingw32-make.exe")
$ErrorActionPreference = "Stop"
$fallbackToolBin = 'D:\gw\xpack-arm-none-eabi-gcc-14.2.1-1.1\bin'
$fallbackMake = 'D:\gw\x86_64-16.1.0-release-mcf-seh-ucrt-rt_v14-rev0\mingw64\bin\mingw32-make.exe'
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
