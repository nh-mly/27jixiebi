# 双机遥操作架构

当前链路为小臂电机 → 小臂 PC → gRPC → 大臂 PC → 大臂电机。

| 模块 | 职责 |
|---|---|
| `master_pc/` | 只读小臂电机反馈，应用主端标定，映射模型角，发布目标。 |
| `follower_pc/` | 预览或接收目标，检查跟随条件，生成参考角，复用现有 CAN 控制循环。 |
| `communication/` | 创建 gRPC 或 UDP 传输，处理连接、发送队列和链路认证。 |
| `communication/daplink_transport.py` | 由调用方提供字节流读写，接收固件反馈，向大臂提交统一关节命令。 |
| `follower_firmware/` | 可移植 C11 协议接口，输出候选目标和有效性，供后续大臂固件接入。 |
| `shared/` | 定义关节状态、命令、反馈及 V1 载荷编解码。 |
| `configs/` | 集中列出主从的电机配置入口、映射和默认网络参数。 |
| `can/`、`rm_comm/` | 提供原有读角、姿态查看、重力补偿和赛场通信入口。 |

两台 PC 各自打开自己的 CAN 适配器。小臂标定负责解释小臂编码器读数，大臂用自己的标定校验反馈和生成本机命令。两端通过共享消息传递大臂模型坐标下的目标。

## 模型和配置

| 用途 | 模型或文件 |
|---|---|
| 当前小臂采集 | [主端电机表](../config/teleop_master_motors.json)、[小臂零位和符号](../config/teleop_master_calibration.json)。发布角度的流程直接使用标定和映射。 |
| 当前大臂跟随与本地重力工具 | [arm_v7 URDF](../gravity/arm_v7_model/urdf/arm_v7.urdf)、[电机表](../config/motors.json)、[大臂标定](../config/arm_v7_calibration.json)、[策略](../config/gravity_trial.json)、[调参](../config/gravity_tuning.json)。 |
| 小臂本地重力工具 | `--small-arm` 使用上述主端电机表和标定，以及 [Custom controller 2 URDF](../gravity/arm_v7_model/urdf/custom_controller_2.urdf)、[策略](../config/small_arm_gravity_trial.json) 和 [调参](../config/small_arm_gravity_tuning.json)。[操作说明](../使用说明_旧六轴.md) |

小臂与大臂各有七个独立的 STL 文件，分别存放在 `gravity/arm_v7_model/custom_controller_2_meshes/` 和 `gravity/arm_v7_model/meshes/`。两套模型均可随主仓库分发。详见 [模型来源](../gravity/arm_v7_model/来源说明.md)。

## 启动与兼容

新入口为 `python -m master_pc.app`、`python -m follower_pc.app preview` 和 `python -m follower_pc.app follow`。新入口默认使用带 TLS 的 `grpc`。现有可信局域网命令显式选择 `grpc-lan`。

`python -m rm_comm.teleop send/preview` 与 `python can\gravity_comp.py --mode follow` 的参数和原 UDP 默认值继续支持。操作命令见 [双机主从跟随](../双机主从跟随.md)。

## 固件接入边界

无线 DAPLink 方向已按双向字节流实现 PC 适配器和 C 接收接口，应用层协议草案已完成桌面互测。当前双机 CLI 继续使用 gRPC 或 UDP。实际设备的数据接口、带宽、板级时序和电机控制接入留待硬件确认。见 [接入说明与复测](daplink.md)。
