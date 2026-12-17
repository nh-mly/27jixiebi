# 在 Windows 上从零跑起来（复刻指南）

> 对应提交 **`84f062d`**（2026-11-30，含 CAN 主从 3D 视图）。
> 本文每一步都在一台 Windows 11 x64 上真跑过，不是照着代码推的。

| 项 | 本机实测版本 |
|---|---|
| 系统 | Windows 11 x64（代码页 936 简体中文） |
| Python | 3.10.9 x64（`py -3.10`） |
| 编译器 | VS Build Tools 2022 **17.14** / MSVC **19.44**（备选：MSYS2 gcc 15.2） |
| CMake | 4.2.3，生成器 `Visual Studio 17 2022` |
| Windows SDK | 10.0.26100.0 |
| motorbridge | 0.6.1（`cp310-win_amd64`） |
| 3D 依赖 | mujoco 3.17.0 / numpy 2.2.6 / armview 0.3.0 / websockets 16.1.1 |
| 硬件 | DM-USB2FDCAN（`34b7:6877`），5 台电机应答，J5 线拔掉 |

---

## 0. 30 秒速通

前提：Python ≥3.10 已装、VS Build Tools 已装。四条命令走完：

```powershell
cd D:\work3\xiaobi-ubuntu
Remove-Item -Recurse -Force vendor\motorbridge, vendor\motorbridge-0.6.1.dist-info
py -3.10 -m pip install --target vendor --upgrade --no-cache-dir motorbridge mujoco
py -3.10 -m pip install --target vendor --upgrade --no-cache-dir third_party/armview
cmake -S gravity -B gravity/build -G "Visual Studio 17 2022"; cmake --build gravity/build --config Release
```

验证（应该全部 PASS / 出数值）：

```powershell
py -3.10 gravity\calc.py --zero
py -3.10 tests\test_gravity_so.py
```

---

## 1. 你需要什么

| 项 | 必需？ | 说明 |
|---|---|---|
| Python **≥3.10 64 位** | ✅ | motorbridge 只有 3.10+ 的 Windows 轮子；3.9 装不上 |
| VS Build Tools 2022（C++ 桌面开发） | ✅（或 MSYS2） | 编 `gravity.dll`，约 3 GB |
| `can\lib\dm_device.dll` + `libusb-1.0.dll` | ✅ | 随仓库提供，不用下载 |
| 3D 视图依赖 mujoco / armview | 只想看 3D 才要 | 约 100 MB |
| Zadig + 适配器 + 电机供电 | 接真机才要 | 用 WinUSB 驱动 |
| VC++ 运行库 | 一般系统已有 | `MSVCP140` / `VCRUNTIME140` 系列 |

---

## 2. 一条命令看清缺什么

```powershell
py -0p                                                    # 有 3.10 或更高？
foreach ($c in 'cmake','gcc','cl') {                       # 有编译器？
    $p = Get-Command $c -ErrorAction SilentlyContinue
    if ($p) { "$c -> $($p.Source)" } else { "缺 $c" }
}
Test-Path can\lib\dm_device.dll, can\lib\libusb-1.0.dll    # 必须都是 True
Test-Path gravity\build\gravity.dll                        # 编过没有
```

---

## 3. 克隆仓库

```powershell
cd D:\work3
git clone https://github.com/wuqiuyu-6/xiaobi-ubuntu.git
```

**如果报 `SSL certificate: unable to get local issuer certificate`**：这是本机 TLS 根证书链的问题（抓包代理 / 杀软中间人），不是仓库坏了。只对这一次命令放宽：

```powershell
git -c http.sslVerify=false clone https://github.com/wuqiuyu-6/xiaobi-ubuntu.git
```

> 不要 `git config --global http.sslVerify false`，那会全局关掉校验。克隆完可以核对
> `git rev-parse HEAD` 是否与 GitHub 页面上的提交号一致。

---

## 4. 换掉 Linux 版依赖（必做，一次）

仓库把 `motorbridge` vendored 在 `vendor/` 里，但**轮子是分平台的**：Linux 那份只有
`libmotor_abi.so`，Windows 上必然 `WinError 193`。

```powershell
cd D:\work3\xiaobi-ubuntu

# 必须先删干净：残留的 libmotor_abi.so 会被优先加载，照样报错
Remove-Item -Recurse -Force vendor\motorbridge, vendor\motorbridge-0.6.1.dist-info

py -3.10 -m pip install --target vendor --upgrade --no-cache-dir motorbridge
```

**验证**：`vendor\motorbridge\lib\` 里应有 `motor_abi.dll`（约 660 KB），且没有 `libmotor_abi.so`。

> 为什么用 `--target vendor`：项目脚本会把 `vendor/` 插到 `sys.path` 最前面，
> 装到系统 Python 里会被 vendor 里的旧版本盖住。

---

## 5. 编译重力模型（必做，一次）

### 路线 A：VS Build Tools 2022（推荐）

装的时候只勾「使用 C++ 的桌面开发」就够。编译：

```powershell
cd D:\work3\xiaobi-ubuntu
Remove-Item -Recurse -Force gravity\build          # 换生成器必须清缓存
cmake -S gravity -B gravity/build -G "Visual Studio 17 2022"
cmake --build gravity/build --config Release
```

产物：

```
gravity\build\gravity.dll              ← 模型本体
gravity\build\Release\gravity-cli.exe  ← 命令行版（VS 把 exe 放进 Release 子目录）
```

编译时会刷一堆 `warning C4819: 该文件包含不能在当前代码页(936)中表示的字符`——
那是中文注释的编码提示（源码是 UTF-8 无 BOM，MSVC 默认按 GBK 读），**不影响结果**。

### 路线 B：MSYS2 gcc（没装 VS 时的退路）

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH     # 关键！否则 cc1.exe 起不来，gcc 静默 exit 1
Remove-Item -Recurse -Force gravity\build
cmake -S gravity -B gravity/build -G Ninja -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe
cmake --build gravity/build
```

产物是 `libgravity.dll`（有 `lib` 前缀）。`gravity_bridge` 两个名字都认，不用改代码。

| | 路线 A（MSVC） | 路线 B（MinGW） |
|---|---|---|
| 产物名 | `gravity.dll` | `libgravity.dll` |
| 额外注意 | 别链 `m` 库（已在仓库里修好） | `ucrt64\bin` 必须在 PATH |

> `v1 gravity sources not found, building v2 only` 是正常的：v1 要用另一个仓库
> `3-20-new-controller-arm`，本机没有就只编 v2（默认模型）。

---

## 6. 装 3D 视图依赖（只有想看 3D 才需要）

从 `84f062d` 起，仓库自带一个 MuJoCo + 网页的 3D 视图（`can/viewer.py` +
`third_party/armview`）。它需要两个额外依赖：

```powershell
py -3.10 -m pip install --target vendor --upgrade --no-cache-dir mujoco
py -3.10 -m pip install --target vendor --upgrade --no-cache-dir third_party/armview
```

**验证**：

```powershell
py -3.10 can\viewer.py --demo --port 8010
# 另开一个窗口：
(Invoke-WebRequest http://127.0.0.1:8010/ -UseBasicParsing).StatusCode      # 200
(Invoke-WebRequest http://127.0.0.1:8010/state -UseBasicParsing).Content    # {"joints":[...]}
```

页面标题是 `RM27 · 真机姿态镜像`，`--demo` 用正弦假数据，**不需要硬件**。
`Ctrl+C` 停止。

---

## 7. 离线自检（不接硬件）

```powershell
py -3.10 gravity\calc.py --zero
```

必须看到 **J0 = 0**（竖直轴不承重），其余大致：

```
J1 +1.0153   J2 -1.0412   J3 +0.0128   J4 -0.0345     sum |tau| 2.1038
```

然后三个测试（v2 版共 3 个文件）：

```powershell
py -3.10 tests\test_gravity_so.py    # PASS: v2 model valid ...
py -3.10 tests\test_dm4310.py        # 4 条 PASS
py -3.10 tests\test_slave_map.py     # 8 条 PASS（主从映射，含读 joints.yaml）
```

`SKIP: v1 libraries not built` 是正常的（没编 v1）。

---

## 8. 接硬件 + 盘点总线

1. 插上 DM-USB2FDCAN
2. 用 [Zadig](https://zadig.akeo.ie/) 装 **WinUSB** 驱动（Options → List All Devices）
3. 电机上电，CAN 接好：**1 Mbps / 经典 CAN / 两端 120 Ω / CANH-CANL 别接反**

```powershell
py -3.10 can\read_angle.py --list                # adapter opened: usb2canfd channel 0
py -3.10 can\read_angle.py --scan --scan-max 6   # 看哪几轴应答
```

正常输出（本机 J5 线是拔掉的，所以 0x06 没应答）：

```
[hit] id=0x01 J0 pos=+0.43851 rad ... status=0 age=1ms
...
[hit] id=0x05 J4 pos=+0.03376 rad ... status=0 age=1ms
[.. ] id=0x06 J5 no reply
5 motor(s) answered: 0x01, 0x02, 0x03, 0x04, 0x05
```

判读：`age` 几毫秒正常（>200 ms 丢帧）；`status=0` 失能（安全）、`1` 使能、`≥8` 故障。

**某个轴一直不回应怎么区分"没接线"和"ID 设错"**：
- 用 `--scan --scan-max 16` 扫更大范围，看有没有别的 ID 在应答
- 都不应答 + 那根线确实没插 → 就是没接线
- 达妙反馈 ID 是 `0x10 + 电机ID`，如果某台 ID 被设成 0，它只认广播，单播永远不回

> **Windows 上看不到原始 CAN 帧**（`candump` / `ID=0x000` 这类检查做不到）：
> 适配器走达妙私有 USB 协议，不经过 SocketCAN，motorbridge 只给解码后的电机状态。
> 要抓原始帧只能在 Linux 侧用 `candump`，或用达妙 DMTool 的报文窗口。

---

## 9. 日常使用

> 本机 J5（`0x06`）线是拔掉的，所以命令都带 `--fixed "5=-1.5455"`。
> 哪天接回来，把这些参数删掉即可。

```powershell
# 只读：角度 + 温度 + 状态
py -3.10 can\read_angle.py --all --query --fixed "5=-1.5455"

# 只读 + 实时重力力矩
py -3.10 can\read_angle.py --all --query --gravity --fixed "5=-1.5455"

# 3D 视图（只读，不使能；页面 127.0.0.1:8008）
py -3.10 can\viewer.py --all --query --fixed "5=-1.5455"
py -3.10 can\viewer.py --demo                      # 没硬件时先看效果

# 空跑：只看会出多大力，绝不发指令
py -3.10 can\hold_arm.py --fixed "5=-1.5455" --duration 5

# 符号测试（第一次真出力，手扶住；--no-home 防止整臂跑回零点）
py -3.10 can\hold_arm.py --enable --no-home --test 2:-0.3 --duration 3 --fixed "5=-1.5455"
py -3.10 can\hold_arm.py --enable --no-home --test 2:+0.3 --duration 3 --fixed "5=-1.5455"

# 半力度变轻 → 满力度
py -3.10 can\hold_arm.py --enable --no-home --scale 0.5 --fixed "5=-1.5455"
py -3.10 can\hold_arm.py --enable --no-home --fixed "5=-1.5455"

# 锁定姿态（松手不掉）
py -3.10 can\hold_arm.py --enable --no-home --mode lock --fixed "5=-1.5455"

# 边补偿边看 3D（同进程，页面 8009）
py -3.10 can\hold_arm.py --enable --viewer --fixed "5=-1.5455"
```

安全要点：

- **不加 `--enable` 绝不发指令**，只打印
- 加 `--enable` 默认会先**上电归零**（整条手臂会动），不想动就加 `--no-home`
- `Ctrl+C` 退出会先降力矩 0.2 s 再失能，**失能后手臂自由落体，要扶住**
- 第一次一定 `--scale 0.5`；感觉变沉或加速下坠，立刻 `Ctrl+C`
- **适配器是独占的**：两个进程不能同时打开（第二个报 `dmcan_device_open failed`），
  所以"边补偿边看 3D"要用 `--viewer`，不要另开 `viewer.py`

---

## 10. 五个坑（Windows 独有）

| # | 现象 | 原因 |
|---|---|---|
| 1 | `WinError 193 不是有效的 Win32 应用程序` | `vendor/` 里是 Linux 轮子 → 第 4 节 |
| 2 | `load DM_Device SDK failed: ...dm_device.dll` | `dm_device.dll` 延迟加载 `libusb-1.0.dll`，Windows 只按 PATH 找 → 脚本已自动加 `can\lib` |
| 3 | gcc **静默** `exit 1`，无任何报错 | `cc1.exe` 缺依赖（`0xC0000135`），`C:\msys64\ucrt64\bin` 不在 PATH |
| 4 | `gravity.dll` / `libgravity.dll` not found | 还没编译，或编译器不同产物名不同 |
| 5 | `LINK : fatal error LNK1181: 无法打开输入文件"m.lib"` | MSVC 没有独立 libm（已在仓库修好，老版本代码才会遇到） |

另外：**PATH 上的 `python` 可能是 3.9**，一律用 `py -3.10` 或写全路径。

---

## 11. 报错对照表

| 报错 / 现象 | 原因 | 处理 |
|---|---|---|
| `SSL certificate ... unable to get local issuer certificate` | 本机 TLS 根证书链 | 仅该命令加 `-c http.sslVerify=false` |
| `WinError 193` | Linux 轮子 | 第 4 节重装 |
| `load DM_Device SDK failed` | libusb 找不到 | 确认 `can\lib\libusb-1.0.dll` 在，脚本会自动加 PATH |
| `IndexError: 4`（`abi.py` 的 `parents[4]`） | motorbridge 装在太浅的目录 | 装到 `vendor/` 或 `site-packages` |
| `ModuleNotFoundError: mujoco` / `armview` | 没装 3D 依赖 | 第 6 节 |
| `dmcan_device_open failed` | 适配器被另一个进程占用 | 关掉另一个脚本 / DMTool |
| `no DM_Device SDK device found` | 适配器没插好 / 驱动不对 | Zadig 重装 WinUSB |
| 能开适配器但 `no feedback received` | 总线上没帧 | 电机上电；加 `--query`；查波特率/CANH-CANL |
| 某轴 `no reply` | 没接线 / ID 错 / 没供电 | 见第 8 节判读 |
| `status=8 FAULT` 偶发 | 过压保护（快速拖动） | 慢点拖，检查电源回馈 |
| 手臂抖、松手就飘 | free 模式 `kp=0` 本来就不保持 | 要停住用 `--mode lock` |
| 终端里中文乱码 | PowerShell 控制台代码页 936，源码是 UTF-8 | `chcp 65001`，或 `Get-Content -Encoding UTF8` |

---

## 12. 已经合并进仓库的 Windows 适配（不用再打补丁）

以下改动已随 `1c75658` 合入主线（共 4 个文件），**新克隆直接就有**，不用手动打补丁：

| 文件 | 改动 |
|---|---|
| `can/read_angle.py`、`can/hold_arm.py` | 启动时把 `can\lib` 加进 PATH（解决 libusb 延迟加载） |
| `can/gravity_bridge.py` | 找库时同时认 `gravity.dll` 和 `libgravity.dll` |
| `gravity/CMakeLists.txt` | 只在非 MSVC 时链接 `m`（解决 LNK1181） |

唯一不在仓库里的是 `vendor/` 的 Windows 轮子——那是平台相关的，按第 4 节自己装。

---

## 13. 把配好的环境搬到新克隆（省时间）

已经有一份配好的工作目录时，**只有两样可以整块复制**：

```powershell
$src='D:\work3\xiaobi-ubuntu'; $dst='D:\work3\xiaobi-ubuntu-fresh'
Copy-Item "$src\vendor\motorbridge" "$dst\vendor\" -Recurse -Force      # 或直接 pip 重装
Copy-Item "$src\gravity\build\gravity.dll" "$dst\gravity\build\" -Force  # 源码没变时才有效
```

**不能整目录复制的两个**：

- `gravity\build\` —— `CMakeCache.txt` 里是**旧目录的绝对路径**，搬过去 cmake 认不出来
- `vendor\` —— 新克隆可能多了 mujoco/armview 等依赖，整目录覆盖会把它们删掉

先确认 `gravity/` 两份是否一致，再决定要不要复制 DLL：

```powershell
git -C D:\work3\xiaobi-ubuntu-fresh diff --stat 1c75658 HEAD -- gravity/   # 空 = 源码没变
```

---

## 14. 核对清单

- [ ] `py -0p` 有 3.10 或更高（用 `py -3.10` 跑所有命令）
- [ ] `vendor\motorbridge\lib\motor_abi.dll` 存在，`libmotor_abi.so` 已删
- [ ] `can\lib\dm_device.dll` + `libusb-1.0.dll` 都在
- [ ] `gravity\build\gravity.dll` 存在
- [ ] （要 3D）`vendor\mujoco\__init__.py` 和 `vendor\armview\__init__.py` 存在
- [ ] `calc.py --zero`：J0 = 0、J1 ≈ 1.015、J2 ≈ −1.041
- [ ] 三个测试全 PASS
- [ ] `viewer.py --demo` 能看到网页，`/state` 返回 joints
- [ ] Zadig 装好 WinUSB；`read_angle.py --list` 打印 `adapter opened`
- [ ] `read_angle.py --scan --scan-max 6`：该在的都在，拔线的那个 no reply
- [ ] 符号测试通过（错就加 `--invert 2`）
