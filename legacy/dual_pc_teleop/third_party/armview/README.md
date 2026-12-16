# armview

六轴机械臂的**位姿可视化**：MuJoCo 位姿会话 + 网页界面。

从 [rm27-arm-mirror](https://github.com/wuqiuyu-6/rm27-arm-mirror) 的网页上位机里抽出来的，
只依赖 `mujoco` 和 `numpy`，**不认识串口、帧协议和标定文件**——串口、CAN、回放、假数据
都能驱动同一个页面。

## 安装

```bash
pip install -e packages/armview        # 在本仓库里
```

## 用

```python
from armview import ArmModel, PoseSession, PoseViewer

session = PoseSession(ArmModel())              # 默认用包内自带的 arm_v7 模型
viewer = PoseViewer(session, port=8008, title="arm-pc-sim · 主从仿真").start()
print(viewer.url)                              # http://127.0.0.1:8008

session.feed([0, 0, 0, 0, 0, 0], tau=[0]*6, source="demo")
```

外部数据源只需要按 60 Hz（或任意频率）调用 `session.feed(q, tau=...)`：

* `q`：6 个关节角，**rad，模型坐标**，顺序 `joint1..joint6`；
* `tau`：6 个力矩（N·m），可选，只用于显示；
* `source`：数据源标签（`serial` / `can` / `replay`），显示在页面状态栏。

## 接口

| 方法 | 作用 |
|---|---|
| `PoseSession(model).feed(q, tau=None, raw=None, source=None)` | 推入一帧关节角（线程安全） |
| `PoseSession.set_status(ok, message, port, source)` | 更新“数据源已连接/断开”状态 |
| `PoseSession.set_gripper(open_)` / `toggle_gripper()` | 仿真夹爪（模型有夹爪时生效） |
| `PoseSession.start()/stop()` | 60 Hz 位姿循环（也可以手动 `step_once()`） |
| `PoseSession.snapshot()` | `/state` 用的字典快照 |
| `PoseViewer(session, port=8007, title="…").start()/stop()` | 起/停 HTTP 服务；`title` 决定页面标题，`url` 可直接打开 |

## HTTP 端点

| 端点 | 内容 |
|---|---|
| `GET /` | 页面（包内 `static/`，前端构建产物） |
| `GET /scene.json` | 模型几何（首次请求生成后缓存） |
| `GET /pose` | 每个 body 的 `[x, y, z, qw, qx, qy, qz]` |
| `GET /state` | 关节角、力矩、数据源状态、帧率 |
| `GET /gripper?open=0\|1` | 夹爪（模型没有夹爪时 `ok=false`） |

## 前端

源码在仓库根的 `webapp/`（Vite + TypeScript + three）：

```bash
cd webapp && npm install
npm run dev      # 开发：热更新，接口代理到 127.0.0.1:8007
npm run build    # 构建产物直接写进 packages/armview/src/armview/static/
```

## 模型

默认模型是 `arm_v7_scene.xml`（六轴，无夹爪），随包分发。换模型：

```python
ArmModel("path/to/arm_v7_gripper.xml")   # 带两指夹爪的版本
```

或设环境变量 `ARMVIEW_MODEL`。

## 许可

MIT。
