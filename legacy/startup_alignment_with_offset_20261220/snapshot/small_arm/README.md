# 小臂 · Custom controller 2

在此目录运行 Python。支持 Python 3.10 及以上，Windows USB-CAN 使用本地 vendor 和 hardware/lib 的驱动。仅无线串口需要 pyserial，新环境可用 python -m pip install -r requirements.txt。

## 离线检查与只读命令

~~~powershell
$py = 'D:\Anaconda3\python.exe'
& $py -B -X utf8 -m unittest discover -s tests
& $py can\check_gravity.py --validate
& $py can\check_gravity.py --zero --viewer
& $py can\read_angle.py --all --print-config
& $py -m communication.daplink_serial --list
~~~

下面的命令会访问电机适配器。每次只运行一条，使用前退出查看器和其他控制程序。

~~~powershell
& $py can\read_angle.py --all --query --duration 5
& $py can\check_gravity.py --live --viewer
& $py can\gravity_comp.py --status
& $py app.py --scale 0.3 --show-torque all
~~~

app.py 与 can/gravity_comp.py 使用同一入口。默认只读，兼容旧参数 --small-arm。实时三维查看器默认地址为 http://127.0.0.1:8010 。

## 文件导航

| 需求 | 入口 |
|---|---|
| 六轴读角、USB-CAN 及状态 | [hardware](hardware/) |
| 重力矩及本地模型 | [dynamics](dynamics/) |
| 实时控制与记录 | [control](control/) |
| 调整参数、选轴和异常退出 | [重力补偿调试](docs/重力补偿调试.md) |
| 方向与零位 | [电机标定](docs/电机标定.md) |
| 无线回环与串口测试 | [DAPLink 通信](docs/DAPLink通信.md) |
| 数据格式 | [通信协议](docs/通信协议.md) |

无线自检单独启动。`app.py` 默认不发送大臂目标；增加 `--enable --teleop --follow-joints ...` 可在小臂重力补偿时让大臂增量跟随，共用一次 USB-CAN 连接。完整命令见[重力补偿主从跟随](docs/重力补偿主从跟随.md)。

启动低速对齐已重新加入：`--align-small` 按对应姿态标定的 sign/zero 对齐，完成后切回增量跟随；需先更新匹配固件，见[启动低速对齐与关节偏置](docs/启动低速对齐与关节偏置.md)。历史原始角直接对齐版本仍保存在 [legacy](../legacy/low_speed_alignment_20261219/README.md)。

键盘夹爪：`py -3.10 -m communication.gripper_keyboard --port COM15`；O 到0rad打开、C 到2rad闭合、空格保持当前位置。与主从跟随同时用时增加 `--gripper-keyboard`，需先烧录新版大臂固件，见[键盘夹爪控制](docs/键盘夹爪控制.md)。
