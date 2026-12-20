# 历史归档

本目录不参与两个现行工程的运行、编译和测试。历史资料中的绝对路径及硬件参数仅适用于当时的环境。不要从历史副本直接操作电机。

为保留旧 Python 包的导入关系，双 PC 遥操作、旧大臂 PC 调试和通信栈作为一组保存在 dual_pc_teleop，旧文件名和相对位置不变。

| 内容 | 位置 |
|---|---|
| 已撤回的启动低速对齐（含对应姿态偏置、软限位检查和完成切换） | [带偏置低速对齐归档](startup_alignment_with_offset_20261220/README.md) |
| 已替换的夹爪键盘力矩控制（现改为0～2rad位置控制） | [夹爪力矩历史版本](gripper_torque_20261219/README.md) |
| 已撤回的低速原始角对齐实现、恢复补丁和改动说明 | [低速对齐归档](low_speed_alignment_20261219/README.md) |
| gRPC、Protobuf 生成代码、UDP | [通信模块](dual_pc_teleop/communication/) |
| gRPC 依赖 | [依赖表](dual_pc_teleop/rm_comm/requirements-grpc.txt) |
| 主端与从端 | [旧主端](dual_pc_teleop/master_pc/) 和 [旧从端](dual_pc_teleop/follower_pc/) |
| 早期 RM 通信 | [rm_comm](dual_pc_teleop/rm_comm/) |
| 大小臂共用的 PC 调试代码、固定姿态短测 | [can](dual_pc_teleop/can/) |
| 历史模型和参数 | [gravity](dual_pc_teleop/gravity/) 和 [config](dual_pc_teleop/config/) |
| 旧版集成测试 | [tests](dual_pc_teleop/tests/) |
| 早期 USB-CAN 和串口工具 | [old_tools](old_tools/) |
| 旧采集数据 | [old_logs](old_logs/) |
| 设计文档 | [docs](dual_pc_teleop/docs/) |
