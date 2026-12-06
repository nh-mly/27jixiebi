# Windows 使用说明（CMD）

项目目录：`D:\work3\xiaobi-ubuntu-fresh - 01`。当前使用 COM13 串口转 CAN，串口波特率默认 921600。

## 1. 每次打开终端先执行

按 `Win + R`，输入 `cmd`，回车，然后执行：

```bat
cd /d "D:\work3\xiaobi-ubuntu-fresh - 01"
set "PATH=D:\Anaconda3;%PATH%"
python -c "import sys, struct; print(sys.version); print(sys.executable); print(struct.calcsize('P')*8, 'bit')"
```

应显示 `D:\Anaconda3\python.exe`、Python ≥3.10、64 bit。

`cd` 决定脚本在哪个文件夹；`set` 让当前窗口优先使用 Anaconda Python。之后可直接写 `python`，无需重复完整路径。重新打开 CMD 后，重新执行上面三行；不会永久修改系统 PATH。

## 2. 读取电机

先断开 DMTool 对 COM13 的连接，接好 CANH/CANL，并给电机独立供电。扶稳机械臂；读取程序不提供支撑力。以下指令在上面的同一个 CMD 中执行，每次只运行一条；按 `Ctrl+C` 停止。

**只看配置，不连接硬件：**

```bat
python can\read_angle.py --all --print-config
```

**读取全部电机 10 秒：**

```bat
python can\read_angle.py --transport dm-serial --serial-port COM13 --all --query --duration 10
```

**持续读取全部电机：**

```bat
python can\read_angle.py --transport dm-serial --serial-port COM13 --all --query
```

**J6 夹爪没接线时，持续读取 J0～J5：**

```bat
python can\read_angle.py --transport dm-serial --serial-port COM13 --all --query --fixed "6=0"
```

`--fixed "6=0"` 只跳过 J6，不会置零或锁住夹爪。只读 J0 时，将 `--all` 换成 `--motor 0`。

**保存 CSV（J6 未接线）：**

```bat
if not exist logs mkdir logs
python can\read_angle.py --transport dm-serial --serial-port COM13 --all --query --fixed "6=0" --csv "logs\motors-01.csv"
```

文件位于项目的 `logs` 文件夹。下一次可换成 `motors-02.csv`；同格式的已有文件会追加记录。J6 接好后，删除 `--fixed "6=0"` 即可采集七轴。

## 3. 常见问题

| 提示 | 处理 |
|---|---|
| Python 版本过低或解释器不对 | 重新执行第 1 节的 `set` 和版本检查。 |
| COM13 拒绝访问 | 断开 DMTool，停止其他读取程序；同一串口只能由一个程序使用。 |
| `BLOCKED` | 该轴量程核对失败。查看后面的原因：超时检查接线/供电/ID/CAN 波特率；量程不符则核对型号和参数。 |
| `TIMEOUT` / `INVALID` | 数据缺失或无效，不能用作控制输入。 |
| `CSV header differs` | 换一个新的 CSV 文件名。 |

`pos` 是原始编码器角度（rad），没有应用标定零点；`tor` 是反馈力矩（N·m）。`VERIFIED` 表示量程与配置相符，不等于型号被唯一识别。

无回复时，可停止读取后运行只读地址探测：

```bat
python can\discover_motors.py --transport dm-serial --serial-port COM13 --start-id 0 --end-id 6
```

## 4. 重力补偿的下一步

姿态核对和新 URDF 重力只读计算已实现，完整步骤见 [重力补偿只读调试.md](重力补偿只读调试.md)。在第 1 节设置好 CMD 后执行：

```bat
python can\check_gravity.py --live --serial-port COM13 --viewer --csv logs\gravity-j5-j4-01.csv j5 j4
```

浏览器打开 http://127.0.0.1:8010。末尾 `j5 j4` 表示只返回 J5、J4 力矩；可换成任意 `j0`～`j5` 组合，大小写均可，不指定则默认 J5。仍需读取全部六轴，不会只读所选轴。

新工具默认 `dm-serial`，自动读 J0～J5，计算六轴，只显示/记录所选关节的理论补偿力矩，不输出控制。现场姿态和方向需对照确认。

低倍率实际输出已提供独立的 `can\gravity_comp.py`，默认只预览，加 `--enable` 才输出；参见 [低倍率重力补偿调试.md](低倍率重力补偿调试.md)。先从 `python can\gravity_comp.py --scale 0.1 j4` 预览开始。J5 在低倍率下仍可能低于 MIT 可表达的半步长，这类输出会被阻止。

当前 `hold_arm.py` 仍使用旧电机地址、统一型号、USB SDK 和旧重力模型，还会默认回到编码器 0；不能直接用于这台机械臂。位置方向已经初步标定，力矩方向尚未实测。

标定数据及 URDF：`D:\work3\arm_v7_标定资料_2026-12-04`。URDF 的 `joint1～joint6` 对应机械臂 J0～J5；J6 是夹爪开合，不参与六轴姿态控制。

技术细节见 [七电机只读采集](can/七电机只读采集.md)。旧流程保存在 [使用说明_旧六轴.md](使用说明_旧六轴.md)，仅供历史参考。

逐轴参数统一编辑 `config\gravity_tuning.json`（倍率、总力矩上限、正常阻尼、方向），重启生效。具体字段和 CMD 示例见 [逐轴重力调参说明](逐轴重力调参说明.md)。

当前位置 PD 保持新增 `--mode lock`，支持 J0～J4；启动捕获当前姿态，不回零。需配置正的 `hold_kp/hold_kd` 或通过命令覆盖。操作见 [当前位置保持说明](当前位置保持说明.md)。
