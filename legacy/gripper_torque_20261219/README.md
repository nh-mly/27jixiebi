# 夹爪键盘力矩控制历史版本

按用户要求，现行 CAN6 夹爪已改为 0～2 rad 位置环，原固定力矩实现归档到本目录，不参与现行工程编译。

`snapshot/` 保留修改前 12 个相关文件及原相对路径，复制后逐个校验哈希。包含大臂夹爪状态机、输出接入点、参数、测试、Makefile，以及 Python 键盘、UART7 发送和使用说明。此快照包含此前完成的六轴增量跟随整合，不要用整份历史文件覆盖后续功能。

## 历史行为

- O：负力矩打开，C：正力矩闭合，幅值各 3 N·m。
- 空格：Kp=Kd=前馈力矩=0，电机保持使能。
- 0x0302 `button[0]=0/1/2`，`button[1]=0xA6`。
- 超过 150 ms 无有效夹爪帧时清零；UART7 接管后不回退旧 USART1 夹爪按键。
- 用户报告未按键或空格后仍持续抖动/嗡鸣，根因尚未实机定位；不要把历史版本当作已解决该问题的实现。

## 现行位置版改动

- `manipulator_config.h`：位置端点 0/2 rad，O=0、C=2；Kp=5、Kd=0.2、参考速度0.3 rad/s。
- `gripper_control.c/.h`：MIT 位置参考、实测姿态初始化、空格捕获一次位置保持、150ms超时保持、故障释放、退出释放。
- `manipulator.c`：下发位置/Kp/Kd，前馈力矩为0，移除旧 USART1 夹爪固定力矩回退。
- Python：空格语义改为保持，退出发送释放动作3；位置版标记改为0xA7，防止混淆历史力矩报文。
- 六轴跟随和窗口0.80f保持原样。

`restore_torque.patch` 可用于检查和恢复本次差异；只归档，没有应用。之后若又修改过通信或夹爪代码，应手动合并，不要强制覆盖：

```powershell
cd D:\work3\yaocaozuo\27jixiebi
git apply --check legacy/gripper_torque_20261219/restore_torque.patch
# 将来明确需要恢复时才执行：
git apply legacy/gripper_torque_20261219/restore_torque.patch
```

`manifest.json` 记录快照和位置版对应文件的SHA-256。恢复力矩版本必须同步更新Python与板端并重新编译烧录，不能只换一个文件或一端程序。
