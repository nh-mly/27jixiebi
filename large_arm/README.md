# 大臂固件 · STM32H723VGT

在此目录打开工程。主程序由 Makefile 构建，保留 HAL、FreeRTOS、原有电机配置、USART1 和重力补偿。启动原应用会进入电机任务。下列命令只编译，不下载。

当前启动行为为 **FREE（mode1）+额外2kg负载**，六轴不启用位置保持；仍会按原时序自动使能并逐渐加入负载补偿。模型假设额外2kg位于原夹爪质心；空载使用前需显式切换负载配置。收到有效USART1关节目标，或带正确负载标记/轴掩码的UART7目标后才进入mode3位置跟随。UART7无控制标记的通信测试帧、仅夹爪帧、非法目标不会开启六轴位置环。

跟随指令超过150ms、目标非法或六轴掉线后退出自动位置跟随；反馈健康时回到FREE负载补偿，掉线期间沿用零输出处理。FREE与mode3切换保留重力升力进度。安全故障/重力abort不会被模式切换自动清除；故障仍按原保护流程处理。

启动模式在`application/manipulator/manipulator_config.h`的`MANIP_GRAVITY_MODE`（当前1），自动跟随开关为`MANIP_FREE_START_TELEOP`；默认负载在`modules/gravity/gravity_payload_urdf.h`的`GRAVITY_PAYLOAD_DEFAULT_PROFILE`（当前1=负载）。负载质量、倍率、方向和限幅在`modules/gravity/gravity_payload_urdf.c`。上位机遥操作需显式使用`--payload 2kg`，否则现有上位机默认`empty`会主动切回空载；本改动不修改上位机默认值。

## 编译

需要 Arm GNU Toolchain 14.2 和 GNU Make。工具已在 PATH 中时可省略路径设置。下面是本机 PowerShell 示例。

~~~powershell
$env:ARM_GCC_BIN = 'D:\tools\arm-gnu-14.2\bin'
& .\build.ps1 -Make 'C:\msys64\ucrt64\bin\mingw32-make.exe'
& .\daplink_test\build.ps1
& .\tests\check.ps1 -Compiler 'C:\msys64\ucrt64\bin\gcc.exe'
py -3.10 -B tests\check_free_start.py --compiler C:/msys64/ucrt64/bin/gcc.exe
~~~

| 输出 | 用途 |
|---|---|
| build/Manipulator_10010.hex | 原控制固件。上电后会执行原有电机控制流程 |
| build/daplink_test/uart7_test.hex | UART7 协议自检（PE7/PE8）。无 CAN 初始化，无运动控制 |
| build/daplink_test/uart7_echo_test.hex | UART7 回显/心跳测试，配合上位机 `--echo` 诊断串口方向 |
| build/host.exe | 桌面协议校验，使用本地 C 编译器 |

## 维护入口

- [主任务](application/manipulator/manipulator.c) 和 [参数](application/manipulator/manipulator_params.h)
- [动力学实现](modules/gravity/) 和 [参考模型](model/arm_v7.urdf)。模型文件仅供查阅，修改它不会自动更新 C 参数。
- [通信协议](doc/通信协议.md)、[板端实现](modules/protocol/daplink/) 和 [接线](doc/UART7接线说明.md)
- [原工程资料](doc/原工程_README.md)

UART7 自检和正式控制程序分别编译。正式固件已支持 UART7 0x0302 六轴跟随及 CAN6 键盘夹爪位置控制（位置环开合，反馈力矩达到各自阈值后保持，默认均0.1N·m），不能把测试固件作为正式固件使用。键盘操作和参数见[键盘夹爪控制](../small_arm/docs/键盘夹爪控制.md)。
