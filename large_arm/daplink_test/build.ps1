param([string]$ToolBin = $env:ARM_GCC_BIN)
$ErrorActionPreference = "Stop"
$previousTmp = $env:TMPDIR, $env:TMP, $env:TEMP
$Protocol = Join-Path $PSScriptRoot '..\modules\protocol\daplink'
if (!$ToolBin) { $ToolBin = Split-Path (Get-Command arm-none-eabi-gcc.exe -ErrorAction Stop).Source }
Push-Location "$PSScriptRoot\.."
try {
    $base = "build/daplink_test/uart8_test"
    New-Item -ItemType Directory -Path "build/daplink_test" -Force | Out-Null
    $env:TMPDIR = (Resolve-Path "build/daplink_test").Path
    $env:TMP = $env:TEMP = $env:TMPDIR
    & "$ToolBin\arm-none-eabi-gcc.exe" -mcpu=cortex-m7 -mthumb -mfloat-abi=hard -mfpu=fpv5-d16 -std=c11 -Os -g -Wall -Wextra -Werror -ffunction-sections -fdata-sections -DSTM32H723xx -IDrivers/CMSIS/Device/ST/STM32H7xx/Include -IDrivers/CMSIS/Include "-I$Protocol" daplink_test/uart8_test.c "$Protocol/arm_link.c" Core/Src/system_stm32h7xx.c startup_stm32h723xx.s "-TSTM32H723VGTx_FLASH.ld" -nostdlib -lc_nano -lgcc "-Wl,--gc-sections,-Map=$base.map" -o "$base.elf"
    if ($LASTEXITCODE) { throw "ARM test firmware build failed" }
    & "$ToolBin\arm-none-eabi-objcopy.exe" -O ihex "$base.elf" "$base.hex"
    if ($LASTEXITCODE) { throw "HEX export failed" }
    & "$ToolBin\arm-none-eabi-size.exe" "$base.elf"
    Write-Output "Test only, no flashing: $base.hex"
} finally {
    $env:TMPDIR, $env:TMP, $env:TEMP = $previousTmp
    Pop-Location
}
