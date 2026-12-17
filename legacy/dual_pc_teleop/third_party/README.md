# third_party/armview

`armview`（六轴臂的 MuJoCo 位姿会话 + 网页 3D 显示）的自包含副本，
来源：`rm27-arm-mirror/packages/armview`，版本 `0.3.0`。

放在这里是为了让 arm-pc-sim **不依赖 rm27 的源码目录**：`can/viewer.py` 直接
`import armview`，安装方式：

```bash
.venv/bin/pip install -e third_party/armview
```

## 同步

改上游后重新复制（在 arm-pc-sim 目录下）：

```bash
rm -rf third_party/armview
cp -a ../rm27-arm-mirror/packages/armview third_party/armview
find third_party/armview -name __pycache__ -prune -exec rm -rf {} +
find third_party/armview -name '*.egg-info' -prune -exec rm -rf {} +
.venv/bin/pip install -e third_party/armview
```

模型资产在 `third_party/armview/src/armview/models/arm_v7/`：
- `arm_v7_scene.xml` —— 六轴，无夹爪（默认）
- `arm_v7_gripper.xml` —— 六轴 + 两指夹爪
