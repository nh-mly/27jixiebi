# 固件重力模型（PC 版）

这里**没有重写任何算法**：固件的 C 文件直接拿来编译，参数头文件也是固件那一份。

## 两套模型并存

| | v2（默认） | v1 |
|---|---|---|
| 源码 | `gravity/model/`（本仓库，已从 2.0 模板并入） | `3-20-new-controller-arm/User/gravity/` |
| 几何 | Craig 改进 DH | Craig 改进 DH |
| 质量模型 | **电机集中质量**（每台电机质量挂到指定连杆） | URDF 连杆质量 + 质心 |
| 参数入口 | `robot_parameters.h`（DH/零点/符号/质量/质心全在这） | `gravity_config.h` + URDF 转换 |
| 辨识修正 | 无 | J2/J3 静态辨识（限幅 ±0.40/0.15） |
| 增益 | `GRAVITY_COMP_GAIN 0.6` | `1.0` |
| 产物 | `libgravity.so` | `libgravity_v1.so` |

两套的对外接口完全一致：`GravityComp_Calculate(encoder[6], torque[6])`。

## 源码来源

`gravity/model/` 是从 2.0 模板（`arm-pc-sim/2.0/User/gravity/`）搬进来的副本，
搬入时只改了一个值：`robot_parameters.h` 的 `GRAVITY_COMP_GAIN` 从 `0.6f` 改为 `1.0f`
（实机验证后确认）。

原 `2.0/` 目录不再需要，删掉不影响构建。

## 构建

```bash
cmake -S gravity -B gravity/build
cmake --build gravity/build
```

产物：

| 文件 | 说明 |
|---|---|
| `build/libgravity.so` | **v2**，默认模型 |
| `build/libgravity_v1.so` | v1，与 3-20 固件同配置（含辨识修正） |
| `build/libgravity_cad.so` | v1 且关闭辨识，仅用于对文档基准 |
| `build/gravity-cli` | stdin 每行 6 个编码器角 → stdout 6 个力矩 |

固件换了目录用 `-DGRAVITY_V2_DIR=` / `-DGRAVITY_V1_DIR=` 指定。

## 用法

```bash
# 六轴一起算（默认 v2）
python3 gravity/calc.py --zero
python3 gravity/calc.py --q "0,-1.2,-0.9,0.8,0.3,0"

# 切到 v1 或纯 CAD
python3 gravity/calc.py --q "..." --v1
python3 gravity/calc.py --q "..." --cad

# 指定任意 .so
python3 gravity/calc.py --q "..." --lib /path/to/libgravity.so
```

读角/下发工具同样可以切模型：

```bash
python3 can/read_angle.py --all --query --gravity --gravity-lib gravity/build/libgravity_v1.so
python3 can/hold_arm.py --enable --gravity-lib gravity/build/libgravity_v1.so
```

## 输入口径（重要）

传的是**编码器角**，即固件里的 `motor[i].para.pos`，不是模型角 `q`。
映射在模型内部完成：`q = position_sign × (enc − encoder_zero) + theta_offset`。

两套模型的 `encoder_zero` 不同：

| 轴 | v2 (`robot_parameters.h`) | v1 (`gravity_config.h`) |
|---|---|---|
| J0 | 0.30 | 0.00 |
| J1 | −1.50 | −1.54 |
| J2 | −1.65 | −1.66 |
| J3 | −0.20 | 1.52 |
| J4 | 0.01 | 0.00 |
| J5 | 0.00 | 0.00 |

所以同一个编码器读数在两套模型里对应的姿态不同，**不要混用**。

## 验证结果

`tests/test_gravity_so.py`：

| 检查 | 结果 |
|---|---|
| v1 CAD 零位复现文档基准 | 最大偏差 **7.4e-8 N·m** |
| v1 辨识修正只动 J2/J3 且不超限 | PASS |
| v2 `GravityComp_ModelValid()` | PASS |
| v2 零位力矩合理、J0 力矩为 0、绕竖直轴转不变 | PASS |
| v1 几何自检（J1 竖直轴无重力矩、弯 J2 有响应） | PASS |

v2 的 `GravityComp_ModelValid()` 会检查 `robot_parameters.h` 的自洽性（数值非法、连杆索引越界等），
但**不能证明几何正确**——参数是拟合/标定得到的，仍需实机验证。

## 移植完整度

逐文件对账见 [移植对照.md](移植对照.md)（针对 v1）。
v2 是另一套参数化，对照的是 `arm-pc-sim/2.0` 目录。
