# legacy —— 历史方案（保留备查，不参与主流程）

这里的代码都能跑、都有测试，但**当前主路径不用它们**。留着是因为它们记录了
"为什么最后选了官方 SDK" 的证据链，以后排查或换硬件时可能还有用。

旧六轴 Windows 安装和编译步骤见 [归档的 Windows 复刻指南](Windows复刻指南.md)。当前 arm_v7 的迁移步骤见 [新版 Windows 迁移指南](../Windows复刻指南.md)。

## c-uart —— C 工具 `arm-sim`

从控制板 UART5 读遥测帧（58 字节重力采集帧 / 39 字节角度帧 / 8 字节 J0 帧），
解出六轴角度。需要一根 **USB-串口线** 接板子的 UART5（115200 8N1）。

```bash
cd legacy/c-uart
cmake -S . -B build && cmake --build build
./build/arm-sim --replay sample_frames.bin --motor 0
./build/arm-sim --port /dev/ttyUSB0 --baud 115200 --motor 0
```

为什么没用上：现场只有 USB-CAN 适配器，没有 USB-串口线。

## usbcan —— 旧 USB2CAN 帧格式直读

按达妙资料包里的 `USB 转CAN 帧格式.xlsx` 实现，直接对 `/dev/ttyACM0` 收发。

```bash
python3 legacy/usbcan/read_usbcan.py --port /dev/ttyACM0          # 被动
python3 legacy/usbcan/usb_probe.py --probe                        # 探针
python3 legacy/usbcan/read_motor.py --list                        # 另一套 SDK 绑定（缺 libdmcan）
```

为什么没用上：实测适配器对这套帧**零响应**（连"发送成功"回执都没有），说明
DM-USB2FDCAN 不兼容旧 USB2CAN 帧格式，于是改走官方 `DM_Device SDK`。

## tests

```bash
python3 legacy/tests/test_stream.py       # 需要先编 legacy/c-uart
python3 legacy/tests/test_usbcan.py
python3 legacy/tests/test_serial_pty.py   # 受限环境自动 SKIP
```

## 一个已知差异

`legacy/c-uart/CMakeLists.txt` 的输出目录是 `legacy/c-uart/build/`，测试里的路径已经跟着改好。
