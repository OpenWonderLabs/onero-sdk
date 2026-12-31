# Debug UI 调试面板

`onero_sdk.debugui` 是 SDK 内置的轻量 Web 调试工具，无需额外安装依赖（标准库实现），打开浏览器即可对真机或仿真进行交互式调试。

---

## 启动方式

### 命令行（推荐）

```bash
# 真机 — 单右臂
python -m onero_sdk.debugui --arm right --channel slcan0

# 真机 — 单左臂
python -m onero_sdk.debugui --arm left --channel slcan1

# 真机 — 人形竖直安装且带夹爪补偿的单左臂
python -m onero_sdk.debugui --arm left --channel can0 \
  --mount humanoid_left --gripper-model omnipicker \
  --gripper-protocol omnipicker --gripper-compensation on

# 真机 — 双臂
python -m onero_sdk.debugui --arm both \
  --left-channel slcan1 --right-channel slcan0 \
  --gripper-model omnipicker --gripper-protocol omnipicker \
  --gripper-compensation on

# MuJoCo 仿真（无需硬件）
python -m onero_sdk.debugui --arm both --sim

# 指定端口和绑定地址
python -m onero_sdk.debugui --arm right --channel slcan0 --port 8090 --host 0.0.0.0
```

启动后打开 `http://<机器IP>:8090` 即可访问。

`--gripper-model omnipicker|woan_picker` 只选择 Link7 上的视觉模型；`--gripper-protocol omnipicker|onero` 才启用实体 CAN 控制，两者不会自动修改 TCP、payload 或重力补偿。协议必须由用户明确指定，SDK 不自动探测，也不会在通信失败时回退到另一种协议。OmniPicker 默认 `Force=0x20`、`Vel/Acc/Dec=0xFF`，可用 `--gripper-force` 和 `--gripper-speed` 调整；最大力高速闭合存在夹伤和机构冲击风险。

Woan Picker 使用 H1 v1.3 模型中的 8 个可动关节、零位偏置和开合行程；左右臂使用相同 Link7→工具安装变换。OmniPicker 来源 URDF 将机构关节冻结为 fixed，因此其浏览器动画是视觉近似。配置实体协议后，Gripper 页签拖动时只预览，释放后发送一次真实位置命令，并显示协议与反馈位置；未配置协议时仍是纯视觉预览。协议、端点校准和生命周期详见 [夹爪与工具模型指南](guide_grippers.md)。

> Debug UI 的 3D 场景用于状态显示和目标交互，不是环境碰撞规划器。MoveJ/MoveL/MoveP 会检查关节、速度、IK 连续性等 SDK 安全条件，但不会根据网页中的桌面、墙体或另一条机械臂自动规划避障路径；真机目标必须由操作者确认工作空间安全。

### 嵌入到脚本

如果已有 `Arm` 或 `DualArm` 实例，可以直接传入，避免重复初始化：

```python
from onero_sdk import Arm
from onero_sdk.debugui import start_lab

arm = Arm("A1R", channel="slcan0")
arm.enable()

# block=False: 后台启动，不阻塞脚本
server = start_lab(arm, port=8090, block=False)

# 继续执行其他逻辑 …
arm.movej([0] * 7)

# 先关闭 UI 服务
server.close()
# 二选一：
arm.close()               # 只释放通信资源，不失能
# arm.close(disable=True) # 仅在机械臂已可靠支撑后使用
```

> **真机安全**：关闭 UI、调用 `arm.close()`、退出 `with` 或解释器退出都不会自动失能电机，避免重力负载下突然掉臂。只有在机械臂已得到可靠物理支撑后，才调用 `arm.disable()` 或 `arm.close(disable=True)`。

双臂版本：

```python
from onero_sdk import DualArm
from onero_sdk.debugui import start_lab_dual

dual = DualArm.create(
    left_channel="slcan1",
    right_channel="slcan0",
    arm_spacing=0.36,
)
start_lab_dual(dual, port=8090, block=True)  # block=True 前台运行
```

仿真后端：

```python
from onero_sdk import Arm
from onero_sdk.debugui import start_lab
from onero_sdk.mujoco_backend import MujocoBackend

arm = Arm("A1R", backend=MujocoBackend())
arm.enable()
start_lab(arm, port=8090, block=True)
```

---

## 界面功能

### 3D 视口（左侧）

- 使用 Three.js + URDF Loader 渲染真实网格（从 `onero_sdk/urdf/` 和 `onero_sdk/meshes/` 加载）
- **实线机械臂**：实时跟踪硬件反馈的关节角度
- **轴向幽灵**（Ghost）：跟踪当前 UI 滑条的预览位置，可通过 Ghost 勾选框开关
- **末端球**（MoveL 模式）：拖动彩色球驱动末端运动
- **当前末端指示点**（半透明）：显示硬件反馈的末端位置

鼠标操作：
- 左键拖动：旋转视角
- 右键拖动 / 中键：平移
- 滚轮：缩放
- 左键点击末端球后拖动：驱动 MoveL

### 控制面板（右侧）

每条机械臂对应一个面板，包含以下区域：

#### 刚度预设（Stiffness）

快速切换 `stiff / medium / soft` 三档增益，调用 `arm.set_stiffness()`。适合根据负载和任务快速调整响应特性。

#### 基础控制按钮

| 按钮 | 对应 SDK 调用 | 说明 |
|------|--------------|------|
| **Enable** | `arm.enable()` | 使能电机 |
| **Disable** | `arm.disable()` | 失能电机 |
| **Stop** | `arm.stop()` | 减速停止，中断当前运动 |
| **Home** | `arm.home()` | 所有关节归零位 |

#### MoveJ 标签页

关节空间运动，对应 `arm.movej(joints, speed=…)`。

- 7 个滑条对应 7 个关节角（rad），范围从 URDF 限位读取
- **Auto**：打勾后拖动滑条自动发送（300ms 节流），松手立即发送
- **Apply**：手动触发一次发送
- **Ghost**：开关幽灵预览
- **speed**：关节速度（rad/s），传给 `arm.movej(speed=…)`；A1 自动限制 J1–J4 ≤ 3 rad/s、J5–J7 ≤ 6 rad/s

#### Servo 标签页

100 Hz 实时关节空间伺服，对应 `arm.servoj(joints, kp, kd)`。

- **Start**：启动 100 Hz 伺服循环，记录当前位置为初始目标
- **Stop**：停止伺服循环
- **kp / kd**：增益参数，直接传入 `arm.servoj(kp=…, kd=…)`
- 伺服激活后拖动滑条实时更新目标，绿点脉冲表示循环运行中

> ⚠️ 伺服模式与 MoveJ / MoveL / MoveP / Home 互斥。阻塞运动执行期间，新运动请求会返回 `motion already in progress`，不会通过急停路径取消当前轨迹；需要中止时请显式点击 **Stop**。

#### MoveL 标签页

笛卡尔直线运动，对应 `arm.movel(position, speed=…)`。

- 可直接输入目标 X/Y/Z，或点击 **Current** 填入当前末端位置
- **Drag Ball**：显示世界坐标三轴操纵器；红/绿/蓝箭头分别对应 world X/Y/Z，并与场景原点三轴保持一致；平面手柄控制 XY/XZ/YZ；拖动只预览，松手后发送一次 MoveL。球和 URDF 模型的位置使用服务端返回的 `pose_frame`、`R_world_base`、`base_position`，不会在 world-frame 双臂模式中重复应用安装变换
- **Apply**：提交一次完整直线运动，不会在拖动期间反复取消和重启轨迹
- **Stop**：停止当前运动并隐藏控制球
- 目标位置可任意拖动或输入；可达性由 IK 和 URDF 关节限位判断
- 执行前检查完整 IK 路径的关节连续性；轻微的速度超限会被限速，只有相邻路径点出现明显 IK 分支跳变时才拒绝整条轨迹并保持原位
- 未指定姿态时保持命令开始前的当前姿态
- **speed**：工具速度（m/s）

#### MoveP 标签页

笛卡尔点到点运动，对应 `arm.movep(position, speed=…)`。

- 输入目标 X/Y/Z，或点击 **Current** 填入当前末端位置
- **Drag Ball**：与 MoveL 一样使用 XYZ 三轴及平面手柄预览目标，松手后发送一次 MoveP
- **Apply**：目标位姿先解 IK，再执行关节空间插值
- 路径不保证为直线；需要直线路径时使用 MoveL
- 目标位置可任意拖动或输入；可达性由 IK 和 URDF 关节限位判断
- 未指定姿态时保持命令开始前的当前姿态，因此“位置可达”不代表“保持该姿态也可达”；接近工作空间或腕关节限位时可能安全拒绝
- 端点 IK 使用最多 50 次迭代及 `1 mm / 2 mrad` 收敛阈值；明显不可达的目标不会下发到真机
- **speed**：关节速度（rad/s）

#### Freedrive 标签页

零重力示教模式，对应 `arm.freedrive_enable(damping=…)` 和 `arm.freedrive_disable()`。

**安装方式** 按钮使用 SDK 的预设名，可选 `upright`、`ceiling`、`a1_vertical`、`side_mount_left`、`side_mount_right`、`humanoid_left` 和 `humanoid_right`。左右臂可独立设置。切换后，3D 模型、末端位姿和重力补偿同步更新。面板中的重力向量按基座坐标系的 X、Y、Z 顺序显示。`humanoid_left` 和 `humanoid_right` 的基座 X 轴都朝上，因此重力向量相同，模型朝向不同。旧预设 `a1_vertical` 与 `humanoid_left` 的朝向相同。

请在运动、Servo 和 Freedrive 均已停止时切换。真机请在使能前设置，仿真可在使能后切换。切换不会发送运动指令，也不会自动启动 Freedrive。设置对当前 Arm 的所有运动模式生效，重启服务后恢复启动配置。

- **Enable**：进入 freedrive，可手动引导机械臂运动
- **Disable**：退出 freedrive，机械臂保持当前位置
- **damping**：关节阻尼（0=无阻力/感觉失重，0.5=轻阻尼，5.0=重阻尼）

> 需要安装动力学依赖：`pip install onero-sdk[dynamics]`

---

## HTTP API（供二次开发）

Debug UI 暴露了完整的 REST API，可从其他工具调用：

### 单臂模式（`--arm right` 或 `--arm left`）

所有端点均以 `/api/` 为前缀。

### 双臂模式（`--arm both`）

左臂使用 `/left/api/`，右臂使用 `/right/api/`。

### 端点列表

| 方法 | 路径 | 参数 | 说明 |
|------|------|------|------|
| `GET` | `/api/state` | — | 完整状态 JSON |
| `GET` | `/api/stream?hz=N` | `hz`=1–50 | SSE 状态流 |
| `POST` | `/api/enable` | — | 使能 |
| `POST` | `/api/disable` | — | 失能 |
| `POST` | `/api/stop` | — | 减速停止 |
| `POST` | `/api/home` | — | 归零位 |
| `POST` | `/api/set_stiffness` | `{"stiffness":"stiff"}` | 刚度预设 |
| `POST` | `/api/movej` | `{"joints":[…],"speed":0.5}` | 关节运动 |
| `POST` | `/api/movel` | `{"position":[x,y,z],"speed":0.1}` | 末端直线运动 |
| `POST` | `/api/movep` | `{"position":[x,y,z],"speed":0.5}` | 末端点到点运动 |
| `POST` | `/api/servo/start` | `{"kp":50,"kd":1.0}` | 启动 100 Hz 伺服 |
| `POST` | `/api/servo/target` | `{"joints":[…],"velocities":[…]}` | 更新伺服目标 |
| `POST` | `/api/servo/stop` | — | 停止伺服 |
| `POST` | `/api/set_mounting` | `{"mounting":"side_mount_left"}` | 切换安装预设，返回更新后的 `state` |
| `POST` | `/api/freedrive/start` | `{"damping":0.5}` | 进入 freedrive |
| `POST` | `/api/freedrive/stop` | — | 退出 freedrive |
| `POST` | `/api/gripper/enable` | — | 仅使能实体夹爪，不使能机械臂关节 |
| `POST` | `/api/gripper/disable` | — | 仅失能实体夹爪 |
| `POST` | `/api/gripper/position` | `{"position":0.0..1.0}` | 实体夹爪开度（0=闭合，1=打开） |

### 状态 JSON 结构

```json
{
  "side": "right",
  "model": "A1R",
  "num_joints": 7,
  "pose_frame": "world",
  "R_world_base": [[0,-1,0],[0,0,-1],[1,0,0]],
  "base_position": [0.0, -0.18, 0.0],
  "mounting": "humanoid_right",
  "gravity_direction": [-9.81, 0, 0],
  "mounting_requires_disable": true,
  "tool_model": {
    "name": "omnipicker",
    "urdf": "omnipicker.urdf",
    "mount_xyz": [0, 0, 0],
    "mount_rpy": [0, 0, -1.5708]
  },
  "gripper": {
    "hardware_control": true,
    "protocol": "onero",
    "enabled": true,
    "position": 0.5,
    "velocity": 0.0,
    "force": 0.0,
    "fault_code": 0,
    "motion_state": 1
  },
  "enabled": true,
  "moving": false,
  "freedrive": false,
  "servo_active": false,
  "joints":  [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  "torques": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  "pose": {
    "pos":  [0.0, 0.0, 0.45],
    "quat": [0.0, 0.0, 0.0, 1.0]
  },
  "limits": [[-1.04, 3.14], …],
  "msg":   "movej done",
  "fault": ""
}
```

SSE 流（`/api/stream`）的每条消息是包含双侧的 JSON：

```json
{
  "left":  { … },
  "right": { … }
}
```

---

## CLI 参数完整列表

```
python -m onero_sdk.debugui --help

  --arm {right,left,both}   控制哪侧机械臂（默认: right）
  --channel CHANNEL         单臂 CAN 通道（默认: slcan0/slcan1 随侧）
  --left-channel CHANNEL    双臂左臂 CAN 通道（默认: slcan1）
  --right-channel CHANNEL   双臂右臂 CAN 通道（默认: slcan0）
  --arm-spacing METERS      双臂基座间距（默认: 0.36 m）
  --mount PRESET            真机或仿真的初始安装方向，default 使用单臂或双臂默认值
  --gripper-model {none,omnipicker,woan_picker}
                            浏览器视觉模型，不隐式选择硬件协议
  --gripper-protocol {none,omnipicker,onero}
                            显式选择实体夹爪 CAN 协议（默认: none）
  --gripper-can-id ID       Legacy 命令 ID（默认: 0x08）
  --gripper-force 0..1      Legacy 力矩（默认: 32/255）
  --gripper-speed 0..1      Legacy 速度（默认: 1.0）
  --gripper-compensation {off,on}
                            是否启用夹爪重力补偿（默认: off）
  --sim                     使用 MuJoCo 仿真后端
  --host HOST               绑定地址（默认: 0.0.0.0）
  --port PORT               TCP 端口（默认: 8090）
```

---

## 快速测试（无硬件）

```bash
# 启动仿真模式
python -m onero_sdk.debugui --arm both --sim --port 8090

# 浏览器打开
open http://localhost:8090
```

仿真模式下 MuJoCo 提供物理仿真，所有 UI 功能均可使用。仿真仍执行关节限位、速度和单步变化限制，但关闭面向真机通信/堵转场景的 tracking-error 急停锁存，避免简化 PD 模型的正常跟踪滞后被误判为硬件故障；真机模式保持完整急停监控。

---

## 依赖说明

| 功能 | 依赖 | 安装 |
|------|------|------|
| 基础 UI（MoveJ / MoveL / Servo） | 标准库 + numpy | 核心包已包含 |
| Freedrive | pinocchio | `pip install onero-sdk[dynamics]` |
| 仿真后端 | mujoco | `pip install onero-sdk[sim]` |
| 3D URDF 渲染 | Three.js（CDN） | 无需本地安装 |
