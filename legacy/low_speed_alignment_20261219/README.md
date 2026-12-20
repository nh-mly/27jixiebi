# 暂停的低速原始角对齐实现

更新：经过标定映射的“启动低速对齐后增量跟随”也已按用户要求撤回，归档于[带偏置低速对齐](../startup_alignment_with_offset_20261220/README.md)。现行工程保留增量跟随和位置夹爪。本目录是更早的原始角直接对齐快照，恢复补丁会覆盖后续改动，不要直接应用到现行工程。

按用户要求，低速对齐已从 `large_arm` / `small_arm` 现行运行代码中撤回。原有“小臂重力补偿＋大臂增量跟随”保留。此目录不参与现行工程的编译、运行和测试。

## 归档内容

- `snapshot/`：撤回之前的 12 个相关文件，保留原相对路径；复制后已逐个校验哈希。
- `restore_low_speed_alignment.patch`：从撤回后版本恢复到低速对齐实现的补丁，已通过 `git apply --check`。只记录这些文件的差异，不会重置整个工程。
- `manifest.json`：快照及撤回后文件的 SHA-256。撤回后已移出运行目录的文件，其 `rollback_sha256` 为 null。
- [原实现与限幅说明](原实现与限幅说明.md)：原始使用说明，属于历史资料，里面的 `--align-small` 命令当前不能使用。

## 本次撤回了什么

| 文件 | 撤回内容 |
|---|---|
| `large_arm/application/manipulator/manipulator.c` | 移除固定低速状态、UART7 `button[3]` 判断和固定速度轨迹分支，恢复原 `JointFilter_Update()` |
| `large_arm/application/manipulator/manipulator_config.h` | 移除 `MANIP_U7_ALIGN_BUTTON_INDEX/VALUE` 和 `MANIP_U7_ALIGN_SPEED_RAD_S` |
| `large_arm/modules/algorithm/joint_filter/joint_filter.c/.h` | 移除 `JointFilter_UpdateFixedSpeed()` 及伴随加入的 `stddef.h` |
| `large_arm/tests/check.ps1` | 移除低速轨迹测试构建步骤，保留原协议测试 |
| `large_arm/tests/joint_filter_host.c` | 从现行测试目录移出，源码保留在快照及恢复补丁内 |
| `small_arm/can/gravity_comp.py` | 移除 `--align-small` 参数及传参，保留 `--teleop` / `--teleop-preview` |
| `small_arm/communication/gravity_teleop.py` | 移除原始角直接对齐和 `button[3]=0x5A`；恢复 `big_start + sign*(small-small_start)` 增量映射 |
| `small_arm/tests/test_gravity_teleop.py` | 移除两个原始角对齐测试及对应参数断言，保留重力补偿与跟随集成测试 |
| `small_arm/README.md`、`small_arm/docs/重力补偿主从跟随.md` | 将低速对齐入口说明改为历史归档链接 |
| `small_arm/docs/大臂低速对齐与限幅位置.md` | 移到本目录，改名为 `原实现与限幅说明.md` |

限幅未回退：用户已将 `MANIP_U7_FOLLOW_MAX_OFFSET_RAD` 修改为 **0.80f**，本次原样保留。重力前馈力矩上限、关节软限位、原有故障保护也未调整。此前 Python 和部分说明里仍写 ±0.40 rad，这是数值提示与用户最新固件配置的既有差异，本次不替用户修改。

## 以后如何重新加入

原实现为：上位机选中 `--align-small` 后把小臂原始角作为目标，并在 0x0302 的 `button[3]` 写入 `0x5A`。大臂收到后在 100 Hz 循环中使用固定速度位置参考，每周期前进最多 `speed*dt`，默认 `0.01 rad/s`，直到目标或已有位置限幅；仍使用原 MIT 位置环。原始角相等不保证两臂机械姿态相同。

先在项目根目录检查补丁；以下应用步骤仅供将来明确需要恢复时使用，本次没有执行：

```powershell
cd D:\work3\yaocaozuo\27jixiebi
git apply --check legacy/low_speed_alignment_20261219/restore_low_speed_alignment.patch
git apply legacy/low_speed_alignment_20261219/restore_low_speed_alignment.patch
```

如果之后修改了夹爪或通信代码，补丁可能冲突，应参考差异手动合并，不要直接覆盖整份快照。恢复补丁不会主动改变当前 0.80f 窗口；历史说明中的 ±0.40 rad 需要按实际配置更新。

恢复后离线验证：

```powershell
cd D:\work3\yaocaozuo\27jixiebi\small_arm
py -3.10 -B -X utf8 -m unittest discover -s tests
cd ..\large_arm
.\tests\check.ps1 -Compiler 'C:\msys64\ucrt64\bin\gcc.exe'
```

随后仍需完整编译并烧录匹配的新大臂固件，旧固件不识别低速标记，不能靠只更新 Python 获得固定低速。本实现历史验证为 Python 49 项通过、C 轨迹测试通过、Cortex-M7 语法检查通过；未完成完整固件构建，未烧录或进行实机验证。
