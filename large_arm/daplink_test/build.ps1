param([string]$ToolBin = $env:ARM_GCC_BIN)
$ErrorActionPreference = "Stop"
$previousTmp = $env:TMPDIR, $env:TMP, $env:TEMP
$Protocol = Join-Path $PSScriptRoot '..\modules\protocol\daplink'
$fallbackToolBin = 'D:\gw\xpack-arm-none-eabi-gcc-14.2.1-1.1\bin'
if (!$ToolBin -or !(Test-Path (Join-Path $ToolBin 'arm-none-eabi-gcc.exe'))) {
    $gcc = Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue
    if ($gcc) { $ToolBin = Split-Path $gcc.Source }
    elseif (Test-Path (Join-Path $fallbackToolBin 'arm-none-eabi-gcc.exe')) { $ToolBin = $fallbackToolBin }
    else { throw "arm-none-eabi-gcc.exe not found. Set ARM_GCC_BIN or pass -ToolBin." }
}
$commonFlags = @(
    "-mcpu=cortex-m7", "-mthumb", "-mfloat-abi=hard", "-mfpu=fpv5-d16",
    "-std=c11", "-Os", "-g", "-Wall", "-Wextra", "-Werror",
    "-ffunction-sections", "-fdata-sections", "-DSTM32H723xx",
    "-IDrivers/CMSIS/Device/ST/STM32H7xx/Include", "-IDrivers/CMSIS/Include",
    "-I$Protocol"
)
$commonSources = @("Core/Src/system_stm32h7xx.c", "startup_stm32h723xx.s")
$targets = @(
    @{ Base = "build/daplink_test/uart7_test"; Sources = @("daplink_test/uart7_test.c", "$Protocol/arm_link.c") + $commonSources },
    @{ Base = "build/daplink_test/uart7_echo_test"; Sources = @("daplink_test/uart7_echo_test.c") + $commonSources }
)
Push-Location "$PSScriptRoot\.."
try {
    New-Item -ItemType Directory -Path "build/daplink_test" -Force | Out-Null
    $env:TMPDIR = (Resolve-Path "build/daplink_test").Path
    $env:TMP = $env:TEMP = $env:TMPDIR
    foreach ($target in $targets) {
        $base = $target.Base
        & "$ToolBin\arm-none-eabi-gcc.exe" @commonFlags @($target.Sources) "-TSTM32H723VGTx_FLASH.ld" -nostdlib -lc_nano -lgcc "-Wl,--gc-sections,-Map=$base.map" -o "$base.elf"
        if ($LASTEXITCODE) { throw "ARM test firmware build failed: $base" }
        & "$ToolBin\arm-none-eabi-objcopy.exe" -O ihex "$base.elf" "$base.hex"
        if ($LASTEXITCODE) { throw "HEX export failed: $base" }
        & "$ToolBin\arm-none-eabi-size.exe" "$base.elf"
        Write-Output "Test only, no flashing: $base.hex"
    }
} finally {
    $env:TMPDIR, $env:TMP, $env:TEMP = $previousTmp
    Pop-Location
}
