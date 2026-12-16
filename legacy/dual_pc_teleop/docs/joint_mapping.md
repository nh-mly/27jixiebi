# 主从关节映射

小臂先按本机标定计算模型角 `q_master = sign_master × (encoder − zero_master)`，再按 [映射表](../config/joints.yaml) 计算 `q_target = map_sign × q_master + map_zero`。映射文件的 `joint1`～`joint6` 分别对应 J0～J5。

大臂收到的是自己的模型坐标目标。检查目标限位与当前姿态后，从实测角度起步生成参考角。控制循环按大臂标定换算 `encoder_ref = zero_follower + sign_follower × q_reference`。

小臂本地标定沿用原工程的六轴零偏 0 和方向 +1，需按竖直参考姿态逐轴复核。跨臂映射表六轴符号均为 −1、偏移为 0，仅应用于大臂目标，J2/J3 对齐仍需现场复核。J4 当前小臂命令／反馈 ID 为 `0x05 / 0x55`，大臂为 `0x04 / 0x14`。联调时比较 `requested`、`reference` 和 `measured`。
