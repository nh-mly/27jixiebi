# 小臂 · Custom controller 2

日常使用先看：[常用运行指令汇总](常用运行指令汇总.md)（默认空载启动、遥操作、负载切换、夹爪与只读）。

在此目录运行 Python。支持 Python 3.10 及以上，Windows USB-CAN 使用本地 vendor 和 hardware/lib 的驱动。仅无线串口需要 pyserial，新环境可用 python -m pip install -r requirements.txt。

大臂负载选择：`app.py --teleop`默认空载，可加`--payload empty`或`--payload 2kg`。不用小臂的单轴负载调试入口为`py -3.10 -m communication.payload_debug`，完整命令和独立参数文件见[负载重力补偿调试](docs/负载重力补偿调试.md)。需要编译烧录新增负载协议的大臂固件。

沿用同一个入口同时运行遥操作、运行中负载切换和键盘夹爪：

```powershell
py -3.10 app.py --enable --teleop --gripper-keyboard --payload empty --follow-joints 0,1,2,3,4,5 --scale 1.0 --duration 0 all
```

E切空载，L切2kg，O打开，C闭合，空格保持夹爪；不需要回车。`--payload`选择启动负载，`--scale`只调小臂倍率。E/L切换时暂停跟随，由板端暂时保持当前位置并用约0.5秒过渡重力前馈；确认完成且收到新遥测后，沿用原来的两臂相对起点恢复跟随，不把位置偏差记为新零位。切换期间的小臂位移仍计入原映射，恢复后按板端轨迹限速趋近最新目标；夹爪动作继续。重复选择已确认的负载不暂停、不重置。O/C不自动选择负载。跟随续接修复需要PC和板端配套更新；首次启动限位、通信超时和故障保护保留。Ctrl+C沿用释放夹爪并退出的行为。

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

启动低速对齐已撤回，当前没有 `--align-small` / `--align-mapping` 参数；使用原增量跟随。带偏置的低速对齐代码、标定和说明保存在 [legacy归档](../legacy/startup_alignment_with_offset_20261220/README.md)，不参与当前运行。

键盘夹爪：`py -3.10 -m communication.gripper_keyboard --port COM15`；O打开、C闭合，反馈力矩达到板端各自阈值后保持（当前打开0.4N·m、闭合0.5N·m），空格保持当前位置。与主从跟随同时用时增加 `--gripper-keyboard`，需先烧录新版大臂固件，见[键盘夹爪控制](docs/键盘夹爪控制.md)。
