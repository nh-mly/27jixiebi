# CAN 路径：用 DM-USB2FDCAN 读电机角度

> **新电机（J0～J6）以 [七电机只读采集](七电机只读采集.md) 为准。**
> `read_angle.py --all` 现在读取 `config/motors.json` 中的七台混合型号电机；
> 主动查询先核对量程，不支持旧六轴 `--gravity`。下文六轴控制/视图是旧硬件记录。

这块适配器（`34b7:6877`，`/dev/ttyACM0`）的 USB 侧协议是达妙私有的，**旧 USB2CAN 帧格式
（`55 AA ...`）实测零响应**，所以走达妙官方 SDK：SDK 自己拆帧，我们只读结果。

## 直接用

```bash
cd ~/workplacedsh/arm-pc-sim

python3 can/read_angle.py --list           # 能不能看到适配器
python3 can/read_angle.py --motor 0        # 被动读 J0（总线上有人发指令时）
python3 can/read_angle.py --all            # 六轴
python3 can/read_angle.py --motor 0 --query  # 总线上没人发指令时，主动请求状态
python3 can/read_angle.py --motor 0 --duration 10 --csv angles.csv
```

默认**只收不发**。`--query` 会定期发一帧"请求状态"（达妙语义的状态查询，不控制运动），
只在总线上没有其他主站时才需要。

## 已经准备好、不需要你下载任何东西

| 组件 | 位置 | 说明 |
|---|---|---|
| `motorbridge` 0.6.1 | `arm-pc-sim/vendor/` | Python 封装，已 vendored，不用 pip |
| `libdm_device.so` v1.1.0 | `can/lib/` | 达妙 DM_Device SDK 后端（Apache-2.0），`read_angle.py` 自动指向它 |

`read_angle.py` 会自动设置 `MOTOR_DM_DEVICE_LIB` 并加 `vendor/` 到 `sys.path`，
所以你只要 `python3 can/read_angle.py` 就行。

> 依赖：libusb（`libusb-1.0-0`），系统一般自带；Python 需要 3.12 x86_64（vendored wheel 的 ABI）。
> 换 Python 版本就重新装：`pip install --target vendor motorbridge`。

## 权限

SDK 走 **libusb** 直接访问 USB 设备（`/dev/bus/usb/003/00x`），**不走** `/dev/ttyACM0`。
当前设备节点是 `crw-rw-rw- root plugdev`，你在 `plugdev` 组里，所以通常直接可用。

如果报 `no DM_Device SDK device found` / permission 错误：

```bash
sudo tee /etc/udev/rules.d/99-dmcan.rules >/dev/null <<'RULE'
SUBSYSTEM=="usb", ATTR{idVendor}=="34b7", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="34b7", MODE="0666", GROUP="plugdev"
RULE
sudo udevadm control --reload-rules && sudo udevadm trigger
```

（串口那条是给下面 `read_usbcan.py` 用的，SDK 不需要。）

## 排查

| 现象 | 原因 |
|---|---|
| `no DM_Device SDK device found` | 适配器没插好、被别的程序独占、或 libusb 权限不足 |
| 能打开但 `no feedback received` | 总线上没有流量 → 加 `--query`；或 CAN 波特率不是 1 Mbps |
| `--query` 也没回 | CANH/CANL 接反、电机没供电、电机 ID 不是 1、终端电阻缺失 |
| 角度一直是 0 | 电机没使能 / 编码器没校准；读的是状态帧不是指令 |

当前 vendored `motorbridge` 0.6.1 的 `from_dm_device` 虽没有 Python 波特率参数，
其底层初始化会使能适配器通道，并设置 CAN 标称 **1 Mbps**、FD 数据段 **5 Mbps**；
电机查询帧使用经典 CAN。电机侧波特率必须匹配 1 Mbps，不能假定程序会保留适配器原设置。

## 直接跑固件的重力补偿（会真的出力）

`hold_arm.py` 复刻固件两种控制律：

- `--mode free`（默认）：`fsm_geforce_off`，`kp=0`、`kd=0.07`，手臂变轻但会飘
- `--mode lock`：`fsm_lock` + `motor_lock()`，`kp=5~12` 平滑、`kd=0.01`，锁定姿态

```bash
# 默认 dry run：只算、只打印，不使能、不发帧
python3 can/hold_arm.py

# 真正驱动，先用一半力矩试
python3 can/hold_arm.py --enable --scale 0.5

# 满补偿
python3 can/hold_arm.py --enable

# 锁定姿态（松手停住）
python3 can/hold_arm.py --enable --mode lock

# 某轴线拔了：冻结在指定角度（当前 J5 就拔了）
python3 can/hold_arm.py --enable --fixed "5=-1.5455"
```

安全设计：
- 不加 `--enable` 只打印，不动电机
- 每轴力矩按固件 `motor_limits` 限幅（0.8/2.9/2.3/1.2/1.2/0.6，含 0.01 余量）
- `Ctrl+C` 退出：先力矩归零 0.2s，再失能；失能后手臂是自由状态，要扶住

## 接固件自己的重力补偿（只算不发）

```bash
cmake -S gravity -B gravity/build && cmake --build gravity/build   # 只需一次
python3 can/read_angle.py --id 0x04 --query --gravity
```

输出会多一段：

```
... | tau[3]=+0.0021 N.m all=[-0.000 +0.277 -1.291 -0.004 +0.246 +0.001]
```

- 读到的那一轴用实时角度，其余五轴用 `--fill` 指定的值（默认全 0）
- `tau` 就是固件 `GravityComp_Calculate()` 的输出，单位 N·m
- 详见 [gravity/README.md](../gravity/README.md)

## 历史方案

早期试过两条路，都收在 [../legacy/](../legacy/) 里，不参与主流程：

- `legacy/c-uart/`：C 工具 `arm-sim`，从板子 UART5 读 58B/39B 遥测帧（需要一根 USB-串口线）
- `legacy/usbcan/`：按旧 USB2CAN 帧格式直读 `/dev/ttyACM0`，实测零响应

## 主从关节映射（小臂 → arm_v7）

仿真里显示的是**大臂 arm_v7**，用现在接的**小臂当主手**去驱动它。两者不是同一台机器，
中间要一层关节映射：

```
sim_q[i] = sign[i] * raw_q[i] + zero[i]
```

* `raw_q` = 小臂的模型角（`GravityComp_EncoderToModelQ` 的输出）
* `sim_q` = arm_v7 在 MuJoCo 里的关节角
* **不截断**：超出从手行程也照原样显示

### 配置

`config/joints.yaml`（唯一来源）：

```yaml
sign:
  joint1: -1.0
  ...          # 六轴整体反向
zero:
  joint1: 0.0
  ...          # 零位偏置
```

默认值取自 `rm27-arm-mirror` 的实测标定（全 −1 / 全 0）。那边的 J2/J3 零位标注为
"待校准"，所以现场如果肘部姿态对不上，按下面的方法重标。

### 标定

**单点法（只求 zero）**

```bash
python3 can/viewer.py --all --query        # 控制台每 2 秒打印一组 raw / sim
```

把小臂摆到可重复姿态，读出 `raw`，则：

```
zero[i] = 期望角[i] - sign[i] * raw[i]
```

**两点法（sign 和 zero 一起求）**

同一关节取两个姿态，间距 > 45°：

```
sign = (q2 - q1) / (raw2 - raw1)
zero = q1 - sign * raw1
```

改完 `config/joints.yaml` 直接重跑，不用重新编译。

### 怎么看映射前后的值

控制台每 2 秒打印一行：

```
map raw=+0.12 -0.05 +0.30 ...  sim=-0.12 +0.05 -0.30 ...
```

`/state` 里也有：`joints` = 映射后，`raw` = 映射前。

> 页面右侧栏只渲染映射后的关节角和力矩（前端是打包好的 bundle，没有 raw 这一栏）。

## 3D 可视化（armview）

把读到的角度送进浏览器里的 3D 页面，**只读**，不发任何控制指令：

依赖是 `armview`（会带 mujoco）。本仓库已经建好 `.venv` 并装好，直接跑：

```bash
.venv/bin/python can/viewer.py --demo                  # 没硬件：正弦假数据，先看页面链路
.venv/bin/python can/viewer.py --all --query           # 真机：主动查询状态 + 3D
.venv/bin/python can/viewer.py --all --query --fixed "5=-1.5455"
```

换机器 / 重装：

```bash
python3 -m venv .venv
.venv/bin/pip install -e third_party/armview   # 仓库内自带的模块（含 mujoco+numpy）
# 若 python3 -m venv 报 ensurepip 缺失：
#   python3 -m venv --without-pip .venv && curl -fsSL https://bootstrap.pypa.io/get-pip.py -o /tmp/get-pip.py && .venv/bin/python /tmp/get-pip.py
```

> 备选（不建 venv）：`python3 -m pip install --target vendor mujoco`，然后用系统
> `python3 can/viewer.py`；脚本会把 `vendor/` 加进 `sys.path`，`armview` 走
> `third_party/armview/src`。两种方式等价，选一种即可（同时装两份 mujoco 也行，只是多占约 100 MB）。
>
> `third_party/armview/` 是从 `rm27-arm-mirror/packages/armview` 复制过来的自包含副本
> （含 MJCF + STL + 前端构建产物），本仓库不再依赖 rm27 的源码目录。
>
> 其它工具（`read_angle.py` / `calc.py` / `hold_arm.py`）继续用系统 `python3`，不需要 venv。

浏览器打开 <http://127.0.0.1:8008> 。

`armview` 用同级 `rm27-arm-mirror/packages/armview` 的源码（脚本会自动加 `sys.path`），
不用 `pip install`；`rm27-arm-mirror/.venv` 里那套解释器也用不上。

页面来自 `armview`（从 rm27-arm-mirror 抽出的可视化包）：关节角先用固件自己的
`GravityComp_EncoderToModelQ` 换算成模型角再显示，所以姿态和重力模型用的是同一套坐标；
右侧「力矩」栏显示 `GravityComp_Calculate` 的结果。

| 参数 | 作用 |
|---|---|
| `--demo` | 不接硬件，用正弦假数据驱动页面 |
| `--all` / `--motor N` | 六轴 / 单轴（默认六轴） |
| `--query` | 主动查询状态（总线上没人发指令时）；不加就是被动监听 |
| `--query-hz` | 查询频率，默认 50 Hz |
| `--fixed "5=-1.5455"` | 某轴没接：固定角度，不查询 |
| `--fill` | 从没上报过的轴的编码器角（默认全 0） |
| `--port` | 网页端口，默认 8008 |
| `--title` | 页面标题，默认 `arm-pc-sim · CAN 主从仿真` |
| `--dm-model` | 达妙电机型号，默认 4310 |
| `--no-gravity` / `--gravity-lib` | 不换算模型角 / 指定 `libgravity.so` |
| `--map PATH` | 主从映射配置，默认 `config/joints.yaml` |
| `--no-map` | 不做映射，直接把主手模型角送去显示 |

没装 `armview` 时脚本会提示安装命令；也可以临时用
`PYTHONPATH=../rm27-arm-mirror/packages/armview/src` 走源码。
