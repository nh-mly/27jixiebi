# Windows 使用手册（CMD）

换电脑或遇到 Python、DLL 和路径报错，先看 [Windows 迁移指南](Windows复刻指南.md)。以下命令中的项目路径与 COM 号按本机填写。

项目目录为 `D:\work3\xiaobi-ubuntu-fresh - 01`。在 CMD 中执行以下命令进入目录并选择 Python：

```bat
cd /d "D:\work3\xiaobi-ubuntu-fresh - 01"
set "PATH=D:\Anaconda3;%PATH%"
python -c "import sys,struct;print(sys.version);print(sys.executable);print(struct.calcsize('P')*8,'bit')"
```

应使用 Python 3.10 或更高版本、64 位。`set PATH` 只影响当前 CMD 窗口。此后用 `python` 即可。

## 通信链路

本机适配器是单路 DM-USB2FDCAN，CAN 通道 0。电机 CAN 波特率为 1 Mbps。主机可以通过两种方式连接同一个 USB-CAN 适配器。

### USB-CAN SDK：`dm-device`

这是近期扫描收到 J0～J5 状态帧、量程核对通过的通路。它通过 DM_Device SDK 直接访问 USB 适配器，不使用 COM 端口：

```bat
python can\read_angle.py --transport dm-device --all --query --fixed "6=0" --duration 5
```

适配器 SDK 会初始化 CAN 通道。若提示找不到 SDK 设备，确认适配器已连接，关闭占用设备的 DMTool，然后再试。

### 虚拟串口：`dm-serial`

这条通路通过 Windows 为适配器分配的 COM 口访问设备。先在设备管理器的“端口（COM 和 LPT）”查看当前号码。号码可能随 USB 插拔变化。以下以 COM10 为例：

```bat
python can\read_angle.py --transport dm-serial --serial-port COM10 --serial-baud 921600 --all --query --fixed "6=0" --duration 5
```

`921600` 是电脑到适配器的串口波特率，不是电机 CAN 波特率。运行前关闭 DMTool 对该 COM 口的连接。

过去测试中 `dm-device` 收到 J0～J5，`dm-serial` 曾能打开 COM 口但没有收到状态帧。通信结果以每次运行输出为准。切换传输方式时，要显式设置 `--transport`。`dm-device` 不要带 `--serial-port`，`dm-serial` 必须提供当前 COM 号。

只检查适配器是否能打开、不查询电机时使用 `--list`：

```bat
python can\read_angle.py --transport dm-device --list
python can\read_angle.py --transport dm-serial --serial-port COM10 --list
```

## 读取、扫描和模型核对

### 读取电机

USB SDK 下只读 J0 五秒：

```bat
python can\read_angle.py --transport dm-device --motor 0 --query --duration 5 --verify-timeout-ms 1000
```

读取 J0～J5 十秒并保存原始角度：

```bat
python can\read_angle.py --transport dm-device --all --query --fixed "6=0" --duration 10 --csv logs\motors-01.csv
```

持续采集时去掉 `--duration`，按 `Ctrl+C` 停止。此程序只查询，不使能电机。

### 发现地址

只请求状态帧，不写参数、不使能或失能电机。USB SDK 通路：

```bat
python can\discover_motors.py --transport dm-device --device usb2canfd --channel 0 --start-id 0 --end-id 6 --feedback-modes offset --timeout 1 --retries 5
```

串口通路示例：

```bat
python can\discover_motors.py --transport dm-serial --serial-port COM10 --serial-baud 921600 --start-id 0 --end-id 6 --feedback-modes offset --timeout 1 --retries 5
```

`[HIT]` 表示对应候选地址收到新的状态帧。当前 J0～J5 配置的命令/反馈 ID 为 `00/10` 至 `05/15`，J6 是 `06/16`。J6 未接线时没有命中符合预期。

### 实时 URDF 姿态核对

SDK 通路：

```bat
python can\check_gravity.py --live --transport dm-device --viewer --csv logs\pose-check-01.csv j0 j1 j2 j3 j4 j5
```

串口通路：

```bat
python can\check_gravity.py --live --transport dm-serial --serial-port COM10 --viewer --csv logs\pose-check-02.csv j0 j1 j2 j3 j4 j5
```

浏览器打开 `http://127.0.0.1:8010`。这只读采集读取全部六轴，命令末尾的关节列表用于选择显示的理论力矩。它不会使能电机。离线零姿态预览命令为：

```bat
python can\check_gravity.py --zero --viewer j0 j1 j2 j3 j4 j5
```

模型几何拟合还需要与每个关节样本对应的实测末端坐标和方向。

## 重力补偿

实际出力前，先扶稳机械臂，确认状态读取、量程、位置方向和 MIT 模式。默认 `gravity_comp.py` 是 free 预览，只有添加 `--enable` 才会控制命令末尾选择的电机。J0～J5 始终全部读取和计算，J6 不在六轴 URDF 中。

### free 预览和试运行

J4 只算不输出：

```bat
python can\gravity_comp.py --transport dm-device --scale 0.1 --duration 3 j4
```

J4 实际试运行三秒并保存 CSV：

```bat
python can\gravity_comp.py --enable --transport dm-device --scale 0.2 --duration 3 --csv logs\gravity-free-j4-01.csv j4
```

持续运行可用 `--duration 0`，按 `Ctrl+C` 结束。free 是重力/拖动辅助，不会捕获固定目标角。

### 每轴单独设置 scale

`--scale` 是全局默认倍率。`--scale-j0` 到 `--scale-j5` 分别覆盖对应电机的重力倍率。例如：

```bat
python can\gravity_comp.py --enable --transport dm-device --scale 1 --scale-j1 0.6 --scale-j4 0.8 --duration 3 --csv logs\gravity-free-scales-01.csv j1 j4
```

J1 的重力倍率为 `0.6 × gravity_gain`，J4 为 `0.8 × gravity_gain`。未单独设置的轴使用 `--scale 1`。最终倍率会在启动信息中按轴显示，CSV 的每轴 `scale` 和 `effective_gain` 列也会记录。

逐轴 scale 只缩放重力前馈，不会缩放保持 Kp/Kd、阻尼、摩擦或 `torque_limit_nm`。倍率大于 1 会请求超过模型标称的重力矩，实际发送仍受总力矩上限约束。显示 `LIMIT` 表示请求被截断，不能用继续增加倍率来消除限幅。

### lock 保持当前姿态

lock 在使能前记录启动姿态作为目标，支持 J0～J4。J0～J4 所选各轴都必须在 `config\gravity_tuning.json` 中有正的 `hold_kp` 和 `hold_kd`。J5 当前不支持 lock。

J4 三秒试运行：

```bat
python can\gravity_comp.py --enable --transport dm-device --mode lock --scale 1 --duration 3 --csv logs\gravity-lock-j4-01.csv j4
```

J1、J2 独立缩放的示例：

```bat
python can\gravity_comp.py --enable --transport dm-device --mode lock --scale 1 --scale-j1 0.7 --scale-j2 0.8 --duration 3 --csv logs\gravity-lock-j1-j2-01.csv j1 j2
```

lock 使用软件位置恢复 PD，不是机械锁止。总输出仍被逐轴力矩上限约束，超过 `hold_error_limit_rad` 会停止并尝试失能。程序正常退出会撤去力矩并失能，因此采集期间和退出时都要托住机械臂。

### 查看或修改逐轴参数

| 文件 | 参数 |
|---|---|
| `config\gravity_tuning.json` | `gravity_gain`、`torque_limit_nm`、`damping_kd`、`torque_direction`、摩擦参数、`hold_kp`、`hold_kd`、`hold_error_limit_rad` |
| `config\gravity_trial.json` | 速度触发、制动、温度和循环时序参数 |
| `config\arm_v7_calibration.json` | 六轴软件零位与位置方向 |
| `config\motors.json` | 型号、命令 CAN ID、反馈 ID |

修改 JSON 后停止并重启程序，无需编译。命令行 `--scale-jN` 只覆盖本次运行，不修改配置文件。

`gravity_tuning.json` 的 `units` 字段包含中文参数说明，逐字段调节方法和当前逐轴数值见 [逐轴重力调参说明.md](逐轴重力调参说明.md)。

## CSV 和故障提示

文件默认写入 `logs`。此次逐轴 scale 更新增加了每轴 `scale` 列，旧 CSV 表头不能混用。每次改变所选轴组合、CSV 字段或采集批次时，使用新的文件名。不同版本表头不一致时程序会报 `CSV header differs`，此时换新文件名。

| 输出 | 含义 |
|---|---|
| `VERIFIED` | 电机量程寄存器与配置一致 |
| `register 21 not received` | 量程查询超时，补偿会在使能前停止 |
| `[HIT]` | 扫描候选地址收到了状态帧 |
| `LIMIT` | 合成输出到达逐轴总力矩上限 |
| `lock tracking error exceeds...` | 关节偏离启动目标超过配置阈值 |
| `Overspeed` / `BRAKE LATCHED` | 重力前馈退出，进入受限 D 项制动 |

J0～J5 软件零位偏移当前设为 0，方向为 `[-1,-1,-1,-1,+1,+1]`。回到硬件标准零位后，先用只读实时模型确认角度接近零，再进行使能测试。电机力矩方向和整机保持能力仍以受支撑的现场测试为准。

更多概览见 [使用说明.md](使用说明.md)，逐轴重力参数见 [逐轴重力调参说明.md](逐轴重力调参说明.md)，lock 参数和原理见 [当前位置保持说明.md](当前位置保持说明.md)。
