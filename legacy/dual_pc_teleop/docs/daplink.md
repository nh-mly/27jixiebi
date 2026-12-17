# 无线 DAPLink 和大臂固件对接

本机 Horco CMSIS-DAP V208 的 CDC 接口为 COM15，USB 标识 FAED:4873。达妙 COM12 由其他程序使用。端口号可能变化。Horco 主机的无线速率配置为 2M，串口自检使用 115200 8N1。实际无线吞吐和延迟仍需接线测量。测试时退出调试、烧录和串口助手，确认主从机已配对。

## 第一步，独立无线回环

从机和主控板完全断开。断电后只把**从机 UART 的 TX、RX 两个信号脚**短接，确认引脚标识，切勿短接电源。按设备要求给从机独立供电。主机接电脑，从机处于无线从机模式。

```powershell
Set-Location -LiteralPath 'D:\work3\xiaobi-ubuntu-fresh - 01'
$py = 'D:\Anaconda3\python.exe'
& $py -m communication.daplink_serial --list
& $py -m communication.daplink_serial --loopback --duration 10
```

使用 pyserial 3.5。默认仅选择唯一匹配的 Horco CDC，可用 `--port COM15` 指定。每次发 74 字节独立测试数据，同一时刻只有一帧等待原样返回。每帧最多等待 250 ms，最多 20 Hz。记录完整返回数、未按时返回数及往返耗时 RTT。回环包的帧头为 LB，区别于正式 AL 应用帧。测试结束后断电拆掉短接线。

## 第二步，STM32H723VGT 双向自检

隔离电机电源。核对板上接口确实引出 PE0 和 PE1，确认两侧为兼容的 3.3 V TTL 电平。断电接线，双方独立供电时只接下表三根线。

| Horco 从机 | STM32H723VGT |
|---|---|
| TX | PE0 / UART8_RX |
| RX | PE1 / UART8_TX |
| GND | GND |

原大臂工程的 USART1 使用 921600 和 0x0302 控制协议，原程序启动后会运行电机任务。UART8 测试固件独立于原程序，只链接启动文件、CMSIS、协议和测试入口。先保存可恢复的原固件。**烧录测试 HEX 会覆盖从 0x08000000 开始的应用，已有引导程序时请先核对内存布局。** 编译脚本不会烧录。

```powershell
& 'D:\work3\manipulator_10010\daplink_test\build.ps1'
# 烧录 build\daplink_test\uart8_test.hex 并退出下载调试后，从小臂工程运行
& $py -m communication.daplink_serial --duration 10
```

板端每 50 ms 发送一次固定六轴测试数值，均为模拟数据。PC 核对测试特征，只应答释放帧，不发送运动目标。PASS 要求至少三次本会话的独立回执且结束前 250 ms 内有回执。gaps 表示反馈序号缺口，invalid 表示无法解析的候选帧。ACK 延迟含下一轮板端反馈的等待时间。发送数与回执数之差不能直接当作无线丢包率。此测试不接入大臂实际控制任务。

## 一条命令复测

在项目根目录运行以下 PowerShell 命令。

```powershell
& 'D:\Anaconda3\python.exe' -B tests\test_daplink.py
```

脚本使用 Python 标准库，在临时目录编译并运行 [C 端测试程序](../tests/arm_link_host.c)。它优先读取环境变量 `CC`，其次在 PATH 查找 GCC、Clang 或 cc，最后尝试本机 MSYS2 的 GCC。测试只用进程管道和模拟时钟。看到 `OK` 表示桌面互测通过。

首个关节示例使用测试映射。J4 输入 +0.125 rad，C 端收到 −0.125 rad，反馈中的模拟实测角为 −0.25 rad。两项分别验证目标传输和实测反馈，实机关节方向以现场标定为准。

## PC 端

把 [DaplinkTransport](../communication/daplink_transport.py) 作为现有 [MasterController](../master_pc/control/master_controller.py) 的传输对象。下例里的 `stream` 由设备适配器提供，`reader` 返回当前小臂的 `JointState`。调用方在同一循环里按顺序完成收包、采样、发送。

```python
from communication.daplink_transport import DaplinkTransport
from master_pc.control.master_controller import MasterController

transport = DaplinkTransport(stream.write)
master = MasterController(mapping, transport, axes=[4])
try:
    while running():
        for reply in transport.feed(stream.read_available()):
            display(reply.feedback, reply.valid_mask)
        valid, target, connected = master.publish(reader.read(), button_held())
        if not valid or not connected:
            clear_button_latch()
        wait_next_tick()
finally:
    transport.close()
```

- `read_available()` 应立即返回已有字节，空闲时返回空字节串。每次 `feed()` 可收到半帧、多帧或带杂字节的数据。解析结果中的 `timestamp` 为 PC 收到反馈的本地单调时钟时间。
- `write(data)` 负责在有限时间内交付整帧并返回字节数，短写触发 `OSError`。设备由调用方关闭。重新打开连接时创建新传输对象和主端控制器。
- 初次连接保持松手，等待从端回报本会话的 `ready`。按下后才请求目标。主端只发送收到本次反馈后采集且年龄低于 120 ms 的目标。反馈中断达到 250 ms 后，发送返回失败。上层应清除按住状态，再次松开并按下。
- 写入成功只表示帧已交给传输层。用 `latest.session_id`、`latest.acknowledged` 和 `latest.feedback.state` 核对固件接收结果。

## 大臂固件

将 [arm_link.c](../follower_firmware/arm_link.c) 和 [arm_link.h](../follower_firmware/arm_link.h) 加入 C11 工程。协议层使用固定缓冲区，要求 IEEE 754 binary32。所有接口由同一任务按顺序调用，板级中断或 DMA 的接收结果先交给该任务。

| 接口 | 调用时机和含义 |
|---|---|
| `arm_link_init` | 初始化时传入本次启动的非零唯一编号及允许的轴掩码。J4 为 `0x10`，六轴为 `0x3F`。每次重启或重置链路都要换启动编号，检查返回值。 |
| `arm_link_feed` | 按到达顺序传入任意长度的字节块和本机毫秒计数。 |
| `arm_link_feedback` | 传入六轴模型角、当前有效轴掩码和本机故障码。将生成的 74 字节帧完整交给发送接口。首帧由大臂发出。 |
| `arm_link_poll` | 每个控制周期调用，持续检测超时。返回 true 提供候选目标，返回 false 清空结构并要求上层撤销远端目标。此时零值属于无效数据，禁止将它解释为回零命令。 |

板上以单调毫秒计数 `uint32_t` 处理有效期，支持计数回绕。板级控制还要独立检查本机反馈、轴限位、速度、起步误差和故障。协议层的 `tracking` 仅表示远端目标有效，实机使能、实际跟随和停机处理由本地控制器决定。

## 应用帧草案 V1

双向定长 **74 字节**，偏移从 0 开始。整数、浮点和 CRC 均为小端。20 Hz 时每个方向需要 1480 字节/秒的净吞吐。若使用 8N1 异步串口，每个方向至少需要 14800 bit/s，实际还要考虑中继开销与延迟。

| 偏移 | 字节数 | 字段 |
|---|---:|---|
| 0 | 2 | ASCII `AL` |
| 2 | 1 | 版本 1 |
| 3 | 1 | 1 表示 PC 指令，2 表示大臂反馈 |
| 4 | 4 | 大臂启动编号 `boot_id` |
| 8 | 4 | 大臂递增的反馈编号 `ticket`，PC 原样回传 |
| 12 | 60 | 指令或反馈载荷 |
| 72 | 2 | 前 72 字节的 CRC16，初值 0xFFFF，反射多项式 0x8408，末尾异或 0，`123456789` 校验值 0x6F91 |

指令沿用 [V1 编码](../shared/protocol/v1.py)。帧偏移 12～15 为 `52 4D 01 01`，16 为 32 位序号，20 为非零会话号，24 为轴掩码，25 为请求位，26～27 保留，28～51 为 J0～J5 六个 float32 目标角。52～71 是 J6 和保留区，全部置零。释放时请求位、掩码和全部目标槽置零。

| 反馈帧偏移 | 含义 |
|---|---|
| 12、16 | 各 4 字节，最近接受的会话和指令序号。初始值为 0。 |
| 20 | 状态值 0 等待松手、1 就绪、2 目标有效、3 超时、4 故障。 |
| 21 | 1 字节板级故障码。0 表示板级未报告故障，缺少有效轴时状态也会进入 4。 |
| 22、23 | 各 1 字节，有效目标掩码、实测有效掩码。 |
| 24、48 | 各 24 字节，六轴实测角和最近有效目标角。单位 rad，仅使用相应掩码选中的槽。 |

从端保留最近 8 次反馈编号及本地发出时刻。接收目标时检查启动编号、会话、序号、轴掩码、有限浮点数和帧校验。超时从被回传编号的**发出时刻**起算 250 ms，延迟抵达的旧包无法延长有效期。指令序号按 32 位循环递增。首次启动、超时和故障恢复后，需要先接受释放帧，再用此后发出的反馈编号接收目标。CRC 用于误码检测，身份认证与无线配对能力需按实际设备确认。

## 拿到硬件后的首轮核对

先确认无线两端是否支持双向二进制透传、单次传输长度、实际往返延迟及断线缓冲行为。再核对大臂工程的数据接收回调、发送方式、单调时钟和本机故障接口。首次联调只采集反馈并观察候选目标，核对释放、超时和重启恢复。
