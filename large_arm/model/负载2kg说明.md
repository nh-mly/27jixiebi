# 空载与2 kg负载模型

| 文件 | 用途 |
|---|---|
| `arm_v7.urdf` | 原始URDF，保留 |
| `arm_v7_empty.urdf` | 与当前固件质量、质心及关节变换一致的空载URDF |
| `arm_v7_payload_2kg.urdf` | 末端link6在空载基础上增加2 kg |

重物暂按与原夹爪重心重合处理，质心为link6坐标下的 `(0.00011626, -0.00000000017146, 0.090593) m`。末端质量从0.270662334 kg增加到2.270662334 kg，其余连杆不变，零位不改。

这些文件用于静态重力计算；惯性张量和外观沿用原URDF，不是已识别实际负载惯性的完整动力学模型。

**默认已恢复空载**。之前固定的 `g_gravity_payload_mass_kg` 已替换，不再使用。

固件不直接读取URDF。空载参数与共同模型计算在 `gravity_urdf.c`；负载参数独立放在 `gravity_payload_urdf.c/.h`，由 `--payload empty/2kg` 选择。

命令、单轴调试和参数保存方法见 [负载重力补偿调试](../../small_arm/docs/负载重力补偿调试.md)。

在large_arm目录可做离线验证，不连接电机、不生成STM32固件：

```powershell
py -3.10 -B -X utf8 tests/check_gravity_payload.py --compiler C:\msys64\ucrt64\bin\gcc.exe
py -3.10 -B -X utf8 tests/check_payload_protocol.py --compiler C:\msys64\ucrt64\bin\gcc.exe
py -3.10 -B -X utf8 tests/check_payload_session.py --compiler C:\msys64\ucrt64\bin\gcc.exe
```
