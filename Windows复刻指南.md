# Windows 迁移指南

适用于当前 `arm_v7` 机械臂的角度读取、网页姿态核对、重力补偿和 `lock` 保持。新电脑按顺序验证项目文件、Python、DLL、适配器及六轴反馈。旧六轴流程见 [旧版复刻指南](legacy/Windows复刻指南.md)。

## 1. 复制项目

从能运行的电脑复制整份项目目录，解压到新电脑。例如放在 `C:\robot\xiaobi`。整个目录可以换盘或改名。首次迁移用短一些的英文路径，方便排查 SDK 路径问题。

| 需要带上的内容 | 用途 |
|---|---|
| `can\` | 脚本、网页资源和 `can\lib\` 中的适配器 SDK |
| `config\` | 电机地址、编码器零位与方向、重力倍率、保持和保护参数。应与实际机械臂配套 |
| `gravity\arm_v7_model\` | URDF 和配套 STL 文件，保留原相对目录 |
| `vendor\motorbridge\` | Python 包和 `lib\motor_abi.dll`。两条通信通路都用它 |
| `tests\`、说明文档 | 离线测试和操作说明 |

当前工作目录里的 `vendor\motorbridge\lib\motor_abi.dll` 被 Git 忽略，**单独克隆一份仓库会缺这个 DLL**。如果使用新克隆，先从已验证的电脑复制同版本的 Windows `vendor\motorbridge\`，或按第 4 节重装。迁移自己调过的参数也要带上本机 `config\`，Git 上的版本可能较早。日志按需复制。`.venv`、Anaconda 安装目录和旧的 CMake 构建目录与原电脑环境绑定，新电脑单独安装 Python。

## 2. 进入新电脑的项目目录并确认 Python

打开 **CMD**，把下方路径改成新电脑的实际项目路径。第一条命令失败时，先找到实际解压位置，再继续。

```bat
cd /d "C:\robot\xiaobi"
dir "can\read_angle.py"
where python
python -c "import sys, struct, platform; print(sys.executable); print(sys.version.split()[0], struct.calcsize('P')*8, platform.machine())"
```

建议使用 **Windows x64 上的 CPython 3.13 x64**，本机已用 Anaconda 的 **3.13.5 AMD64** 验证。项目的解释器检查要求 Python ≥3.10、64 位。运行硬件脚本还要能加载 x64 DLL。Python 版本够高但装成 32 位、装成 ARM64 原生解释器，或命令仍命中另一份 Python，都会影响硬件脚本。

如果输出路径不是你刚安装的 Python，将其所在目录临时放到当前 CMD 的 PATH 最前面。下面的 `Python313` 路径是示例，换成 `python.exe` 所在的实际目录。

```bat
set "PATH=C:\Python313;%PATH%"
python -c "import sys; print(sys.executable)"
```

如果机器有 Python Launcher，也可以用 `py -0p` 查看注册的解释器。`where python` 显示多份时，以 `sys.executable` 为准。

## 3. 离线验证脚本、配置和模型

```bat
python -B can\read_angle.py --all --print-config
python -B can\check_gravity.py --validate j0 j1 j2 j3 j4 j5
python -B can\gravity_comp.py --transport dm-device --zero --scale 1 j4
```

第一条应列出电机型号和地址。第二条应有 `"passed": true`。第三条应显示 `PREVIEW ONLY` 和 J4 的理论力矩。三条均可在未插适配器时运行。当前 URDF 和内置网页使用 Python 标准库，直接运行即可。历史指南中的 CMake、旧重力 DLL、MuJoCo 安装对应旧流程。

要确认模型网格也复制完整，可以执行 `python can\check_gravity.py --zero --viewer j4`，打开 [本机姿态网页](http://127.0.0.1:8010/) 查看机械臂。按 `Ctrl+C` 结束。若端口已占用，加 `--port 8011` 后访问对应端口。

## 4. 离线验证 Windows DLL

两条通路都先验证 `motor_abi.dll`。从项目根目录在 CMD 执行，输出第一行应指向项目里的 `vendor\motorbridge\__init__.py`，第二行应为 `0.6.1`。

```bat
dir "vendor\motorbridge\lib\motor_abi.dll"
python -B -c "import sys; sys.path.insert(0, 'vendor'); import motorbridge as m; print(m.__file__); print(m.abi_version())"
```

选择 USB SDK 通路时，再检查项目自带的 SDK 和 libusb。

```bat
dir "can\lib\dm_device.dll"
dir "can\lib\libusb-1.0.dll"
```

如果 DLL 丢失或 `vendor\motorbridge\lib` 混有旧平台库，优先从工作副本恢复干净的 Windows 包。无法复制时，在缺失或已备份并移出的 motorbridge 安装位置，用当前选中的解释器安装固定版本。若同时存在旧 `vendor\motorbridge` 与 `vendor\motorbridge-0.6.1.dist-info`，先将两者移到项目外作为备份，再运行安装命令，避免残留的 `.so` 优先被加载。

```bat
python -m pip install --only-binary=:all: --target vendor motorbridge==0.6.1
```

该版本在 PyPI 提供 Windows x64 的 CPython 3.10～3.14 轮子，安装时由 pip 选择与当前解释器匹配的包，当前项目在 3.13.5 上做过验证。项目优先导入 `vendor` 中的版本，所以单独安装到系统 Python 的包目录可能不会被使用。恢复后重新执行 ABI 检查。

## 5. 任选一条 CAN 通路验证实机

关闭 DMTool 和其他读取脚本，托稳机械臂，接好 CAN 并给电机供电。按需确认电机侧为经典 CAN、1 Mbps、CANH/CANL 正确并有合适的终端电阻。以下步骤只查询数据。

### A. USB SDK 通路 `dm-device`

在当前单通道适配器上用 USB 模式，通道为 0。SDK 直接访问 USB 接口。若 SDK 找不到设备，在设备管理器按适配器实际硬件 ID 核对接口及驱动。需要配置 WinUSB 时，只选中达妙适配器的 SDK 接口，保留正在使用的 COM 接口驱动。

```bat
python can\read_angle.py --transport dm-device --list
python can\discover_motors.py --transport dm-device --device usb2canfd --channel 0 --start-id 0 --end-id 5 --feedback-modes offset --timeout 1 --retries 5
python can\read_angle.py --transport dm-device --all --query --fixed "6=0" --duration 5 --verify-timeout-ms 1000
```

### B. COM 通路 `dm-serial`

适配器须支持达妙串口桥接协议。在设备管理器的「端口（COM 和 LPT）」查实际 COM 号。以下以 COM10 为例，逐条替换。串口波特率示例为 `921600`，应与适配器串口设置一致。此通路沿用适配器的 CAN 侧设置，仍需与电机侧波特率匹配。

```bat
python can\read_angle.py --transport dm-serial --serial-port COM10 --list
python can\discover_motors.py --transport dm-serial --serial-port COM10 --serial-baud 921600 --start-id 0 --end-id 5 --feedback-modes offset --timeout 1 --retries 5
python can\read_angle.py --transport dm-serial --serial-port COM10 --serial-baud 921600 --all --query --fixed "6=0" --duration 5 --verify-timeout-ms 1000
```

按顺序看结果。

1. `adapter opened` 表示电脑能打开适配器。
2. `[HIT]` 表示收到电机状态帧。当前 J0～J5 的命令 ID 为 `0x00～0x05`，反馈 ID 为 `0x10～0x15`。
3. J0～J5 都显示 `VERIFIED`，且持续出现角度和 `fault=0`，才通过这次只读验证。`--verify-timeout-ms 1000` 表示每次量程寄存器读取最多等 1 秒。`--fixed "6=0"` 跳过未接线的 J6 夹爪。六轴重力计算仍需要 J0～J5 的反馈。

## 6. 核对零位、预览和日常使用

下面用 USB SDK 举例。如果上一步验证的是 COM 通路，将命令中的 `--transport dm-device` 替换成 `--transport dm-serial --serial-port COM10 --serial-baud 921600`，并使用实际端口。

```bat
python can\check_gravity.py --live --transport dm-device --viewer --verify-timeout-ms 1000 j2 j4
```

摆回机械臂参考姿态，核对网页角度和运动方向。先停掉网页读取进程，再运行 `lock` 预览。

```bat
python can\gravity_comp.py --transport dm-device --mode lock --scale 1 --duration 5 --show-torque --csv logs\migration-lock-preview-01.csv j2
```

预览会读取六轴并显示 J2 的 `would_send` 与 `feedback_torque`。实际出力使用带 `--enable` 的指令，先按 [当前位置保持说明](当前位置保持说明.md) 检查姿态、方向、保持增益和支撑。CSV 路径相对于当前 CMD 目录。使用不同关节组合，或切换力矩反馈、Ki 日志列时，换一个新 CSV 文件名。

## 按报错定位

| 报错 | 优先检查 |
|---|---|
| `python` 找不到或仍显示 3.9 | 用 `where python`、`sys.executable` 核对，调整当前 CMD 的 PATH |
| `can't open file ...read_angle.py` | 回到实际项目根目录，用 `dir "can\read_angle.py"` 核对解压层级 |
| `ModuleNotFoundError: motorbridge` | 确认存在 `vendor\motorbridge\__init__.py`，检查 ABI 测试输出的导入路径 |
| `Failed to load motor_abi`、`WinError 126` | 检查 ABI DLL 和它的依赖。DLL 本身存在时也可能缺依赖，优先核对 Microsoft Visual C++ x64 运行库 |
| `WinError 193` | 检查 Python 与 DLL 架构是否一致，以及是否误加载旧的 Linux 库 |
| `DM_Device SDK missing` 或 `load DM_Device SDK failed` | 检查 `can\lib` 下两份 DLL、VC++ 运行库和旧路径。Unicode 路径会尝试暂存到英文缓存目录，缓存失败可迁移至短英文路径 |
| 配置正确但库仍去找原电脑的目录 | 用 `set MOTORBRIDGE_LIB`、`set MOTOR_DM_DEVICE_LIB` 查覆盖值。只有它们确实指向旧电脑文件时，在当前 CMD 执行 `set "MOTORBRIDGE_LIB="`、`set "MOTOR_DM_DEVICE_LIB="` 后重试 |
| `open serial port COMxx failed: 系统找不到指定的文件` | 重新核对设备管理器的实际 COM 号 |
| `Access is denied` | 先关闭占用设备的 DMTool 或另一个脚本 |
| `no DM_Device SDK device found` | 检查 USB 连接、适配器模式、SDK 接口和驱动 |
| `[none]` 或 `register 21 not received` | 适配器能打开时，按第 5 节检查电机供电、CAN 接线、波特率和实际地址。状态帧和寄存器回复要分别确认 |
| `CSV header differs` | 使用新的日志文件名，保留旧采集记录 |

运行库可从 [Microsoft Visual C++ Redistributable](https://learn.microsoft.com/cpp/windows/latest-supported-vc-redist) 获取。日常指令与参数见 [使用说明](使用说明.md) 和 [Windows 使用手册](Windows使用手册.md)。
