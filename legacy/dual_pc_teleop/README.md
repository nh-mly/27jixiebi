# arm-pc-sim

**小臂 Custom controller 2**　在项目根目录用 PowerShell 运行 `& 'D:\Anaconda3\python.exe' can\check_gravity.py --small-arm --live --viewer`，打开 [实时姿态](http://127.0.0.1:8010) 查看六轴角度和理论重力矩。默认使用达妙 USB-CAN。见 [小臂读角、标定和重力补偿](使用说明_旧六轴.md) · [在命令行选轴调倍率](使用说明_旧六轴.md#在命令行选轴调倍率)。

**无线 DAPLink 接口自检**　在项目根目录的 PowerShell 运行 `& 'D:\Anaconda3\python.exe' -B tests\test_daplink.py`。自检会临时编译大臂 C 接口，用模拟角度跑通主端映射、双向传输、释放和掉线恢复。设备接入说明见 [双向字节流协议](docs/daplink.md)。

**大臂 arm_v7** 的 Windows 操作见 [使用说明](使用说明.md) 和 [Windows使用手册](Windows使用手册.md)。COM13 串口转 CAN 默认波特率为 921600。运行前先断开 DMTool。

RM2027 裁判系统、VT13 和自定义终端通信见 [rm_comm 使用说明](rm_comm/README.md)。

两台电脑通过 gRPC 做 J4 预览和只读跟随时，见 [双机主从跟随](双机主从跟随.md)。新版入口为
`python -m master_pc.app`、`python -m follower_pc.app preview` 和 `python -m follower_pc.app follow`。
代码边界、角色配置和兼容命令见 [架构说明](docs/architecture.md)。

图片中的七电机参数、适配器与 H723 接口问题见 [A1–A6 硬件接口核对](A1-A6_硬件接口核对.md)：2026-12-05 已实读确认 J0～J5 的 ID、P/V/T 量程、MIT 模式及 1 Mbps CAN；Kp/Kd 实际量程、J6 当前参数及 H723 固件接口仍待补齐。

在 CMD 中执行（J6 未接线时）：

```bat
cd /d "D:\work3\xiaobi-ubuntu-fresh - 01"
set "PATH=D:\Anaconda3;%PATH%"
python --version
python can\read_angle.py --transport dm-serial --serial-port COM13 --all --query --fixed "6=0"
```

确认 Python ≥3.10、64 位。J6 接好后删除 `--fixed "6=0"`；按 `Ctrl+C` 停止。配置在 `config/motors.json`，技术细节见 [七电机只读采集](can/七电机只读采集.md)。

新 URDF 姿态核对和重力只读计算见 [重力补偿只读调试](重力补偿只读调试.md)：`python can\check_gravity.py --live --viewer j5 j4`，六轴全部计算，按命令末尾的关节参数返回力矩（默认 J5），不控制电机。

低倍率输出使用独立的 [gravity_comp.py 调试流程](低倍率重力补偿调试.md)，默认仅预览，加 `--enable` 才使能所选轴；J4 完成只读姿态核对后，以 20%、3 秒作为首个可量化的短时测试。J5 的低倍率理论补偿可能低于 MIT 力矩分辨率，这类输出会被阻止。

逐轴倍率、总力矩上限、正常阻尼和重力方向修正在 `config/gravity_tuning.json`，重启生效；见 [逐轴重力调参说明](逐轴重力调参说明.md)。初始配置保持原输出水平。

当前位置 PD 保持已提供 `--mode lock`，捕获启动姿态、关闭摩擦助力，支持 J0～J4；默认 hold 刚度/阻尼为 0，需要显式设置。见 [当前位置保持说明](当前位置保持说明.md)。

以下为旧六轴重力、控制和视图记录，尚未适配当前机械臂。

在电脑上跑 CtrBoard 那套六轴机械臂的重力补偿，同时提供一条
"用达妙 USB-CAN 直接读电机角度"的实时链路。

两条链路共用固件自己的模型：**不重写算法，直接把固件源码编译到 PC**。

```
             ┌──────────────────────────────┐
  USB-CAN ──▶│ can/read_angle.py            │
  适配器      │  ├─ DM_Device SDK 读状态      │──▶ pos (rad)
             │  └─ gravity_bridge.py        │──▶ tau (N·m)
             └──────────────────────────────┘
                          │
                          ▼
             ┌──────────────────────────────┐
             │ gravity/libgravity.so        │
             │ = 3-20-new-controller-arm/   │
             │   User/gravity/*.c 原样编译   │
             └──────────────────────────────┘
```

## 文档

- **[Windows使用手册.md](Windows使用手册.md)** —— 当前七电机只读采集，终端与命令逐步说明（推荐从这里开始）
- [小机械臂模型](使用说明_旧六轴.md) —— Custom controller 2 的实时读角和补偿预览
- [使用说明.md](使用说明.md) —— 大臂重力计算和对应配置
- **[Windows 迁移指南](Windows复刻指南.md)** — 当前 arm_v7 的项目复制、Python 和 DLL 检查，以及两条 CAN 通路的验证步骤
- [can/README.md](can/README.md)：读取器细节与权限
- [gravity/README.md](gravity/README.md)：模型来源与验证
- [legacy/README.md](legacy/README.md)：历史方案

## 快速开始

```bash
# 1. 编固件重力模型（只需一次）
cmake -S gravity -B gravity/build && cmake --build gravity/build

# 2. 读电机角度
python3 can/read_angle.py --list                  # 适配器在不在
python3 can/read_angle.py --id 0x04 --query       # 读 ID 0x04 的角度
python3 can/read_angle.py --id 0x04 --query --gravity   # 顺便算重力补偿力矩
python3 can/read_angle.py --scan                  # 扫描 1..8 哪些电机在应答

# 3. 不接硬件也能算六轴重力（任意姿态）
python3 gravity/calc.py --zero                    # 零点姿态
python3 gravity/calc.py --q "0,-1.2,-0.9,0.8,0.3,0"
```

## 目录

| 路径 | 内容 | 状态 |
|---|---|---|
| `can/` | 实时读取：角度、扫描、接重力模型 | ✅ 实机验证（ID 0x04） |
| `gravity/` | 固件重力模型编译成 `.so` + CLI | ✅ 零位对基准 7.4e-8 N·m |
| `tests/` | 当前路径的测试（解码、重力基准） | ✅ 全过 |
| `legacy/` | 早期方案：UART 串口工具、旧 USB2CAN 帧格式实验 | 保留备查，不参与主流程 |
| `vendor/` | `motorbridge` 等 Python 依赖（已 vendored，不用 pip） | — |

## 依赖

- Python 3.12（vendored wheel 的 ABI）、`pyserial`（只在 legacy 里用）
- `libusb-1.0-0`（Linux 系统自带；Windows 用 `can/lib/libusb-1.0.dll`）
- CMake + gcc（只用来编 `gravity/` 和 `legacy/c-uart/`）
- 达妙 `DM_Device SDK`：`can/lib/libdm_device.so`（已放在仓库里）

## 文档

- [can/README.md](can/README.md)：读取器的用法、权限、排查
- [gravity/README.md](gravity/README.md)：模型来源、输入口径、验证结果
- [legacy/README.md](legacy/README.md)：历史方案为什么保留、怎么跑

大臂跟随、姿态核对和本地重力补偿默认读取 `gravity/arm_v7_model/urdf/arm_v7.urdf`。
小机械臂的 URDF 保存为 `gravity/arm_v7_model/urdf/custom_controller_2.urdf`。
根目录 `gravity/` 中编译的旧 C 模型仍是独立的固定参数模型，不会因 URDF 切换而自动改变；
用 `read_angle.py --gravity` 或 `gravity/calc.py` 时请留意这一点。
