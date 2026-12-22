# 电脑直连USB-CAN调试大臂重力补偿

本目录恢复了`legacy/dual_pc_teleop/can`的大臂PC调试用途，使用现行已拆分并验证的反馈、控制循环、启停和SDK代码，不需要运行legacy。参数来自当前`large_arm`的电机、编码器零位方向、拟合模型、空载/2kg重力配置。

这是 **电脑 → USB-CAN → 大臂电机**，不是电脑通过COM15/UART7让STM32计算。无需小臂，也不需要烧录本目录。Python3.10及以上、64位Windows可运行，目录内已包含现有motorbridge与DM_Device运行库。

## 接线与使用前提

1. USB-CAN接电脑，CANH/CANL/GND接大臂总线，电机保留正常供电。默认单通道适配器通道0；现有SDK默认CAN标称1Mbps。
2. 让STM32停止向这条总线发控制指令，最直接的方法是断开STM32与大臂的CAN连接。**只关闭UART上位机不够**，当前固件仍周期性向电机发MIT指令，并可能自动重新使能。
3. 关闭占用同一适配器的达妙助手、其他读角/补偿程序。
4. 本程序默认只读。`--enable j1`只使能J1；没有选中的关节不发送控制帧，也不会自动位置保持，需已有机械支撑。结束时仅对本次尝试使能的轴执行失能并检查回执。

当前STM32的夹爪保持也会在断开CAN后失去持续控制；携带2kg前确认夹持与支撑。PC程序不控制夹爪J6开合，不能代替夹爪保持控制器。

## 1. 先离线检查

```powershell
cd D:\work3\yaocaozuo\27jixiebi\large_arm_pc_debug

# 查看帮助，不连接设备
py -3.10 app.py --help

# 查看七台电机配置，不连接设备
py -3.10 read_angle.py --all --print-config

# 验证空载与负载重力模型，不连接设备
py -3.10 app.py --validate
py -3.10 app.py --payload 2kg --validate

# 查看模型零姿态下J1的力矩，不连接设备
py -3.10 app.py --zero j1
py -3.10 app.py --payload 2kg --zero j1
```

`--zero`是离线计算模型q=0，不是电机置零或回零；`--q=...`同样是离线URDF角度，不是运动目标。

## 2. 读角度与使能状态

```powershell
# 七台电机只读角度，--query允许读取参数和请求反馈，不使能/失能
py -3.10 read_angle.py --all --query --duration 30

# 单读夹爪J6
py -3.10 read_angle.py --motor 6 --query --duration 10

# 检查J0～J5使能状态
py -3.10 app.py --status
```

当前配置：

| 轴 | 型号 | 命令ID | 反馈Master ID |
|---|---|---|---|
| J0 | DM8009 | 0x00 | 0x10 |
| J1 | DM10010 | 0x01 | 0x11 |
| J2 | DM10010 | 0x02 | 0x12 |
| J3 | DM4340P | 0x03 | 0x13 |
| J4 | DM4340P | 0x04 | 0x14 |
| J5 | DM4310 | 0x05 | 0x15 |
| J6夹爪 | DM4310 | 0x06 | 0x16 |

不要套用小臂ID。只读主动查询会核对PMAX/VMAX/TMAX；不一致时打印actual/expected并拒绝按错误比例解码。所有六轴位置都参与重力计算，即使只输出J1，也需J0～J5完整反馈。

J1实际读取的PMAX/VMAX/TMAX为`12.5/25/200`，因此在`motors.json`中为J1单独设置`"mit_profile": "10010L"`，让SDK按这组量程编解码；电机型号仍记录为10010，这不代表重新判定实物型号，也不写入驱动器参数。J2尚无新的实测证据，继续使用原`12.5/20/200`并保留读取校验。

## 3. 实时预览，不出力

```powershell
# 空载J1，读取实际姿态并打印待发送力矩，持续运行
py -3.10 app.py --duration 0 j1

# 负载J1，读取实际姿态并计算2kg补偿，不出力
py -3.10 app.py --payload 2kg --duration 0 j1
```

未加`--enable`时不发送MIT运动指令，不使能或失能，不会修改电机模式、量程或零位。参数/反馈查询仍会发CAN读取请求。

## 4. 单轴自由补偿

先确认STM32已停止发CAN、六轴已失能并有支撑。程序会核对量程、MIT模式、反馈和使能状态，不自动修改驱动器控制模式。

```powershell
# 空载，只启用J1，先按配置重力的10%测试3秒
py -3.10 app.py --enable --scale 0.1 --duration 3 j1

# 2kg负载，只启用J1，按配置倍率持续运行到Ctrl+C
py -3.10 app.py --enable --payload 2kg --scale 1 --duration 0 j1

# 分别设置选中轴的倍率
py -3.10 app.py --enable --payload 2kg --scale-j1 0.9 --scale-j2 1.0 --duration 3 j1 j2

# 明确选择J0～J4，不包含夹爪与低分辨率的J5
py -3.10 app.py --enable --payload empty --scale 0.1 --duration 3 j0 j1 j2 j3 j4
```

`--scale`默认1，即在JSON的`gravity_gain`上再乘1。例如J1配置为1.1，`--scale 0.1`后实际重力倍率为0.11；它不是小臂倍率。`--payload`默认empty，2kg在本程序本地选择URDF和独立调参文件，不会给STM32切换负载。

默认运行3秒、启动/退出各有约1秒升降力；`--duration 0`持续运行。正常Ctrl+C会降力后失能本次选中轴；故障时沿用异常停机/超速刹车流程。最终失能会撤掉支撑力，需机械支撑。

## 5. 每个电机在哪里调参数

- 空载：`config/gravity_tuning_empty.json`
- 额外2kg：`config/gravity_tuning_2kg.json`
- 编码器零位/方向：`config/calibration.json`，保持当前固件零位不变。
- 型号、ID与反馈ID：`config/motors.json`

JSON按`j0`～`j5`分开，J1就修改`j1`项。每个参数的中文含义在JSON的`units`中。每次启动读取，修改后重启程序生效，无需编译或烧录。

| 字段 | 作用 |
|---|---|
| gravity_gain | 该轴重力倍率，再乘CLI的scale |
| torque_limit_nm | 合计软件力矩上限N·m，保留一个编码步长余量 |
| torque_direction | 额外重力方向修正，1或-1 |
| damping_kd | 自由模式反向软件阻尼 |
| friction_coulomb_nm / friction_viscous | 同向摩擦助力及随速度变化部分 |
| friction_deadband_rad_s | 助力启动速度 |
| hold_kp / hold_kd | LOCK位置保持的刚度、阻尼 |
| hold_error_limit_rad | LOCK偏离捕获目标的允许误差 |

命令行也可临时覆盖本次**所选轴**，不会写回文件：

```powershell
py -3.10 app.py --enable --payload 2kg --scale-j1 0.95 --damping 0.1 --duration 3 j1
```

其他覆盖选项有`--torque-limit`、`--direction`、`--friction-c`、`--friction-v`、`--deadband`。一次调整少量参数，先核对方向、重心和是否LIMIT，不能靠继续提高倍率处理限幅。

当前空载/负载参数起点来自现行固件，重力倍率为`1,1.1,1.3,1,1,1`，力矩上限为`0.2,28,18,8,1,0.02 N·m`。它们是调试配置，不是电机额定值。修改本目录JSON不会同步修改STM32的`.c`，调好后需手动将结果填回对应空载/负载参数数组。

## 6. 捕获当前位置保持（LOCK）

```powershell
py -3.10 app.py --enable --mode lock --payload 2kg --duration 3 j1
```

捕获一次当前位置，软件计算重力+保持PD力矩；不回零，不重抓目标，不执行遥操作轨迹。其他未选关节仍不控制。摩擦助力在LOCK关闭，`hold_kd`替代自由阻尼。也可使用`--hold-kp`、`--hold-kd`临时覆盖。

## 7. 日志、保护与区别

```powershell
py -3.10 app.py --payload 2kg --duration 10 --show-torque --csv j1_trial.csv j1
```

上例仍然只是预览；要真正使能需显式加`--enable`。`model`是模型坐标重力，`gravity`是方向/倍率转换后的重力项，`send_arg/would_send`为合计限幅后的请求；`feedback_torque`是驱动器反馈力矩，量程需校验。`q_deg`为URDF角，不是原始编码器角；原始角度可用`read_angle.py`。

- 默认50Hz控制，5Hz打印；`--hz`支持10～100。先使用50Hz，避免把PC调度或反馈积压误认为模型问题。
- 反馈有效期200ms、六轴反馈时间差100ms、循环间隔120ms检查沿用现行PC代码。
- 超速触发3rad/s、刹车包络5rad/s及现有D刹车/失能流程保留。
- 温度采用legacy PC调试策略的60℃，在`config/gravity_trial.json`；这是本程序独立策略，不修改当前STM32固件的温度配置。
- `config/joint_limits.json`保存当前固件软限位供核对，包括J0的`-4.5051585～-1.0145 rad`。**自由软件力矩模式不会提供固件位置环的软限位截断**，退出STM32后不能假定板端限位仍在保护运动；本程序没有自动位置回退。
- J5轴的原模型重心接近其转轴，空载重力可能低于MIT力矩半个编码步长。沿用历史限制，这种情况下`--enable j5`或包含J5的`all`会在连接设备前拒绝，不强行放大或抖动输出；仍可只读预览。需分别核实模型与协议分辨率，不能把零输出当作丢帧。
- J6只在只读工具中出现；不会自动夹紧、保持或失能夹爪，2kg模型也不保证物体被夹住。
- 大臂失能检查失败不代表已成功失能，需要支撑并核实现场状态。USB拔出/电脑进程崩溃时不能依赖Python发出停机帧，驱动器通信看门狗未在本程序中配置。

如需明确失能全部六轴，在具备支撑且确认只有本控制器使用CAN时执行：

```powershell
py -3.10 app.py --disable-only all
```

## 8. 目录与离线测试

```text
app.py                         直连重力补偿入口
read_angle.py                  七电机只读入口
config/                        本目录独立参数
model/                         空载/2kg静态重力模型
control/ hardware/ dynamics/   控制、读取、模型计算
vendor/ hardware/lib/          从现行代码复制的运行库及许可
tests/                         不接硬件的模拟测试
SOURCE_MANIFEST.json            来源及复制时哈希
```

URDF删除了视觉/碰撞网格引用，避免复制大体积STL；质量、质心、关节变换与当前模型一致。惯性张量仍为原模型数据，主要用于静态重力计算，不作为完整负载动力学辨识结果。

```powershell
py -3.10 -B -X utf8 -m unittest discover -s tests
```

代码仅在本目录导入，无需把legacy或small_arm加入PYTHONPATH。`SOURCE_MANIFEST.json`记录来源文件的复制时哈希；本目录部分模块有适配修改，不能把来源哈希当作修改后的文件哈希。
