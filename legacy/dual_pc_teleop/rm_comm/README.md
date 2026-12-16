# RM2027 通信模块

在项目根目录用 64 位 Python 3.10 或更新版本运行。录包回放和协议测试只依赖标准库。实时串口需要 pyserial，自定义终端需要 paho-mqtt 和 protobuf。

```text
python -m pip install -r rm_comm/requirements.txt
python -m unittest discover -s tests -p test_rm_comm.py -v
```

## 车端

常规裁判口接电源管理模块 User 口，使用 115200、8N1。图传口接 VT03/VT13 发送端 UART，使用 921600、8N1。两路都关闭流控。达妙适配器是第三条独立链路。当前项目通常用 COM13 连接达妙适配器。

把实际设备名写进 [config/rm_comm.json](../config/rm_comm.json)，或用命令行覆盖。以下 COM4、COM5 是示例。Ubuntu 上填写实际的 `/dev/serial/by-id/...`。

```text
python -m rm_comm monitor --referee-port COM4 --video-port COM5 --record capture.jsonl
python -m rm_comm replay capture.jsonl
python -m rm_comm replay capture.jsonl --expire-after 2
```

`monitor` 输出 JSON。常规口首批解析比赛状态 `0x0001`、机器人性能 `0x0201` 和缓冲能量及热量 `0x0202`。其他 CRC 正确的常规帧计为未知指令。图传口解析 VT13 和 `0x0311`。VT13 默认按小端读取 CRC 尾字节，可通过 `vt13_crc_byte_order` 调整，以实际固件抓包核对为准。

`arm_command` 显示当前有效的目标请求。在配置的轴范围内按会话和序号验收。相同会话的序号须向前推进，支持 32 位回绕。终端释放控制、指令超时或图传串口断开时清空当前请求。新会话可在原请求释放或过期以后接入。回放使用录包中的相对时间，`--expire-after` 模拟最后一段串口静默。

### 发送反馈

```text
python -m rm_comm monitor --video-port COM5 --send-feedback
python -m rm_comm monitor --video-port COM5 --send-feedback --read-arm --transport dm-serial --serial-port COM13
python -m rm_comm monitor --video-port COM5 --send-feedback --read-arm --transport dm-serial --serial-port COM13 --query-hz 5
```

第一条命令发测试反馈，电机有效位为零，用来验证终端链路。第二条打开达妙适配器并被动读取已有电机反馈，需独占适配器。当前没有反馈流时，可用第三条命令发只读查询，进入循环前会读取并核对所配置电机的 P/V/T 量程。校验不通过的轴标无效。回传默认 10 Hz，可配置到 50 Hz。命令处理仅用于预览，通信模块不会下发电机使能、目标角或力矩。

## 自定义终端

将终端设置为官方终端网络的 `192.168.12.2`。程序默认连接 `192.168.12.1:3333`，MQTT client ID 填实际参赛机器人 ID。下面的 `1` 为红方重装示例。预览命令同时订阅反馈，发送和查看请使用同一个终端进程，以免相同 MQTT client ID 互相断开。

```text
python -m rm_comm terminal --robot-id 1
python -m rm_comm terminal --robot-id 1 --target "J0=0.1,J3=-0.2" --duration 3
```

终端发布 `CustomControl`，并订阅 `CustomByteBlock`。两种 Protobuf 消息都使用编号 1 的 `bytes data` 字段。发布采用 QoS 0、非 retained，默认 20 Hz，最高 75 Hz。正常停止时发释放帧。连接断开时车端按指令超时清除请求。

## 自定义载荷 V1

下表是队内的载荷格式。多字节字段均为小端，角度是 IEEE 754 float32 弧度。

| 偏移 | 字段 |
|---|---|
| 0–3 | `52 4D 01 01`，即标识、版本 1、类型 1 |
| 4–11 | uint32 序号和 uint32 会话号 |
| 12–13 | 有效轴掩码、控制请求标志。标志 bit 0 置位表示持续请求，清零表示释放 |
| 14–15 | 填零 |
| 16–43 | J0～J6 的模型目标角。掩码为零的对应轴忽略 |
| 44–59 | 填零 |

终端固定发送 60 字节。首版允许 J0～J5，J6 无模型角映射。车端回传 300 字节，通过 `0x0310` 封装后是 309 字节。

| 偏移 | 回传字段 |
|---|---|
| 0–3 | `52 4D 01 02`，即标识、版本 1、类型 2 |
| 4–15 | uint32 反馈序号、当前有效请求序号、请求会话号 |
| 16–19 | 编码器有效轴、模型角有效轴、请求轴、是否有有效请求 |
| 20–47 | 7 个编码器角 |
| 48–75 | 7 个模型角 |
| 76–299 | 填零 |

没有有效请求时，其序号、会话号和掩码填零。没有有效反馈的轴也填零，由各自的有效位区分。模型角按项目标定转换，终端收到的请求回显只证明车端收到了有效格式的目标。
