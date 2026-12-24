param([string]$Compiler="gcc.exe")
$ErrorActionPreference = "Stop"
$oldPath = $env:PATH
$env:PATH = (Split-Path (Get-Command $Compiler -ErrorAction Stop).Source) + ";" + $env:PATH
Push-Location "$PSScriptRoot\.."
try {
    New-Item -ItemType Directory -Path build -Force | Out-Null
    & $Compiler "-std=c11" "-Imodules/protocol/daplink" tests/arm_link_host.c modules/protocol/daplink/arm_link.c -o build/host.exe
    if ($LASTEXITCODE) { throw "Host build failed" }
    $frames = Get-Content tests/frames.txt
    $actual = @("B 27 63","T 0","R 4 74 $($frames[1])","T 50","P 51","P 260") | & .\build\host.exe
    $expect = @("1",$frames[0],"OK",$frames[2],"0 0 0 0","0 0 0 0")
    if ($LASTEXITCODE -or ($actual -join "|") -cne ($expect -join "|")) {throw "Protocol mismatch"}
    Write-Output "PASS UART8 protocol vectors"
    & $Compiler "-std=c11" "-Wall" "-Wextra" "-Werror" "-Iapplication/manipulator" tests/gripper_host.c application/manipulator/gripper_control.c -o build/gripper_host.exe -lm
    if ($LASTEXITCODE) { throw "Gripper host build failed" }
    & .\build\gripper_host.exe
    if ($LASTEXITCODE) { throw "Gripper state check failed" }
    & $Compiler "-std=c11" "-Wall" "-Wextra" "-Werror" "-DMANIP_GRIPPER_CLOSE_STOP_NM=0.2f" "-Iapplication/manipulator" tests/gripper_host.c application/manipulator/gripper_control.c -o build/gripper_thresholds_host.exe -lm
    if ($LASTEXITCODE) { throw "Gripper threshold host build failed" }
    & .\build\gripper_thresholds_host.exe
    if ($LASTEXITCODE) { throw "Independent gripper thresholds check failed" }
    & $Compiler "-std=c11" "-Wall" "-Wextra" "-Werror" "-Imodules/algorithm/joint_filter" tests/joint_filter_host.c modules/algorithm/joint_filter/joint_filter.c -o build/joint_filter_host.exe -lm
    if ($LASTEXITCODE) { throw "Joint filter host build failed" }
    & .\build\joint_filter_host.exe
    if ($LASTEXITCODE) { throw "Joint filter check failed" }
} finally {
    $env:PATH = $oldPath
    Pop-Location
}
