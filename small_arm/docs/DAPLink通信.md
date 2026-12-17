# 无线 DAPLink 和大臂固件对接

本机 Horco CMSIS-DAP V208 的 CDC 接口为 COM15，USB 标识 FAED:4873。达妙 COM12 由其他程序使用。端口号可能变化。Horco 主机的无线速率配置为 2M，串口自检使用 115200 8N1。实际无线吞吐和延迟仍需接线测量。测试时退出调试、烧录和串口助手，确认主从机已配对。

## 第一步，独立无线回环

从机和主控板完全断开。断电后只把**从机 UART 的 TX、RX 两个信号脚**短接，确认引脚标识，切勿短接电源。按设备要求给从机独立供电。主机接电脑，从机处于无线从机模式。

~~~powershell
# 从本工程根目录启动
$py = 'D:\Anaconda3\python.exe'
& $py -m communication.daplink_serial --list
& $py -m communication.daplink_serial --loopback --duration 10
~~~

使用 pyserial 3.5。默认仅选择唯一匹配的 Horco CDC，可用 `--port COM15` 指定。每次发 74 字节独立测试数据，同一时刻只有一帧等待原样返回。每帧最多等待 250 ms，最多 20 Hz。记录完整返回数、未按时返回数及往返耗时 RTT。回环包的帧头为 LB，区别于正式 AL 应用帧。测试结束后断电拆掉短接线。

## 第二步，STM32H723VGT 双向自检

隔离电机电源。核对板上接口确实引出 PE7 和 PE8，确认两侧为兼容的 3.3 V TTL 电平。断电接线，双方独立供电时只接下表三根线。

| Horco 从机 | STM32H723VGT |
|---|---|
| TX | PE7 / UART7_RX |
| RX | PE8 / UART7_TX |
| GND | GND |

对端须运行与协议匹配的独立 UART7 测试固件，退出下载调试。仅在确认电机电源隔离后连接测试。正式控制固件不提供这组模拟回执。

~~~powershell
& $py -m communication.daplink_serial --duration 10
~~~

板端每 50 ms 发送一次固定六轴测试数值，均为模拟数据。PC 核对测试特征，只应答释放帧，不发送运动目标。PASS 要求至少三次本会话的独立回执且结束前 250 ms 内有回执。gaps 表示反馈序号缺口，invalid 表示无法解析的候选帧。ACK 延迟含下一轮板端反馈的等待时间。发送数与回执数之差不能直接当作无线丢包率。此测试不接入大臂实际控制任务。

