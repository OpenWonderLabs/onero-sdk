# A1 CAN 设备诊断与单电机替换工具设计

## 1. 目标

在不修改 A1 标准 CAN 布局的前提下，为以下场景提供独立工具：

1. **整机诊断**：检查机械臂所有关节电机以及可选夹爪是否正常通信，读取每个设备的硬件版本、软件版本、子版本和序列号；
2. **单电机替换**：更换某个关节电机时，将替换电机的设备 ID 设置为该关节规定的标准 ID；
3. **安装后验证**：替换完成后重新检查整机布局、通信和版本信息。

工具位于 `onero_sdk.tools`，不依赖 `Arm`、`CanBackend` 或运动控制生命周期，也不改变 `model_registry.py` 中的标准布局。

## 2. 标准 A1 布局

A1L 和 A1R 使用相同的关节设备 ID。ESC ID 是设备主 ID，MST ID 按协议自动关联：

```text
MST_ID = ESC_ID + 0x10
```

| 设备角色 | ESC ID / 设备 ID | MST ID | 是否必需 |
|---|---:|---:|---|
| J1 | `0x01` | `0x11` | 是 |
| J2 | `0x02` | `0x12` | 是 |
| J3 | `0x03` | `0x13` | 是 |
| J4 | `0x04` | `0x14` | 是 |
| J5 | `0x05` | `0x15` | 是 |
| J6 | `0x06` | `0x16` | 是 |
| J7 | `0x07` | `0x17` | 是 |
| Onero 自研夹爪 | `0x08` | `0x18` | 否 |

触觉传感器复用夹爪节点，不占用独立设备 ID。`OmniPickerGripper` 未确认支持同一设备管理协议，不包含在本工具首期范围内。

ID 的作用域是单个 CAN 通道。双臂通常使用不同 CAN 通道，因此两条总线可以各自使用 `0x01..0x08`。

## 3. 产品边界

### 3.1 两种 ID 修改模式

工具允许修改单个设备 ID，但区分两种使用方式：

1. **固定角色模式**：用于准备替换件。用户选择 `J1..J7` 或 `gripper`，工具自动使用标准目标 ID；
2. **高级调试模式**：允许显式指定单个设备的新主 ID，用于研发、产线和故障诊断。

A1 的推荐标准布局仍然是：

```text
J1=1, J2=2, J3=3, J4=4, J5=5, J6=6, J7=7, gripper=8
```

高级调试模式不会修改 `model_registry.py`。如果将已安装设备改离标准 ID，普通 `Arm("A1L"|"A1R")` 将无法访问该设备，直到设备 ID 被恢复。CLI 必须明确提示这一影响。

用户只指定设备主 ID；MST ID 始终由 `MST_ID = ESC_ID + 0x10` 自动生成，不能自由组合。

### 3.2 替换电机必须隔离操作

设置替换电机 ID 时，推荐只将替换电机连接到独立 CAN 通道。不得在完整机械臂仍连接时，把新电机设置为一个已被现有电机占用的目标 ID。

工具在写入前必须满足：

- 总线上只发现一个可管理设备；
- 该设备处于失能状态；
- 目标角色是 `J1..J7`，或明确选择可选的 `gripper`；
- 目标 ID 由角色自动计算；
- 用户明确确认正在操作隔离的替换设备；
- 写入后通过新 ID 重新探测并核对序列号。

### 3.3 固件升级不在首期范围

当前仓库没有正式 Bootloader 协议。设备诊断和 ID 修改可以先实现；固件升级必须等取得镜像格式、Bootloader 命令、CRC、重试和断电恢复规则后再接入。

## 4. 目录结构

```text
onero_sdk/tools/
├── __init__.py
├── omnipicker.urdf
├── woan_picker.urdf
├── can_device.py
├── can_admin.py
└── firmware.py
```

- `can_device.py`：设备探测、整机诊断、版本读取和替换设备 ID 设置；
- `can_admin.py`：CLI 参数解析和输出；
- `firmware.py`：预留正式固件升级实现；
- `debugui` 后续可以复用这些接口，但不包含底层维护逻辑。

## 5. 数据模型

```python
from dataclasses import dataclass
from enum import Enum

class DeviceRole(str, Enum):
    J1 = "J1"
    J2 = "J2"
    J3 = "J3"
    J4 = "J4"
    J5 = "J5"
    J6 = "J6"
    J7 = "J7"
    GRIPPER = "gripper"
    UNKNOWN = "unknown"

class DeviceStatus(str, Enum):
    OK = "ok"
    MISSING = "missing"
    NOT_INSTALLED = "not_installed"
    TIMEOUT = "timeout"
    INVALID_RESPONSE = "invalid_response"
    ID_MISMATCH = "id_mismatch"
    DUPLICATE_RESPONSE = "duplicate_response"
    VERSION_UNREADABLE = "version_unreadable"

@dataclass(frozen=True)
class FirmwareVersion:
    hardware: int | None
    software: int | None
    subversion: int | None

@dataclass(frozen=True)
class CanDeviceInfo:
    role: DeviceRole
    device_id: int
    esc_id: int
    mst_id: int
    serial_number: int | None
    firmware: FirmwareVersion
    status: DeviceStatus
    error: str | None = None

@dataclass(frozen=True)
class ArmDiagnosticReport:
    channel: str
    model: str
    devices: tuple[CanDeviceInfo, ...]
    required_devices_ok: bool
    gripper_present: bool

@dataclass(frozen=True)
class ReplacementResult:
    role: DeviceRole
    before: CanDeviceInfo
    after: CanDeviceInfo | None
    applied: bool
    persisted: bool
    verified: bool
    reboot_required: bool
```

版本寄存器的具体显示格式必须依据固件规则。首版保留原始整数，不自行猜测版本字段的位分配。

## 6. Python API

### 6.1 创建工具对象

```python
from onero_sdk.tools.can_device import CanDeviceTool

with CanDeviceTool(channel="can0") as tool:
    report = tool.diagnose_arm(model="A1R")
```

也可以复用外部 transport：

```python
with CanBus("can0") as bus:
    tool = CanDeviceTool(bus=bus)
```

接口：

```python
class CanDeviceTool:
    def __init__(
        self,
        channel: str | None = None,
        *,
        bus: CanTransport | None = None,
        timeout: float = 0.1,
    ) -> None:
        ...
```

约束：

- `channel` 和 `bus` 二选一；
- 自己创建的 transport 由工具关闭；
- 外部传入的 transport 不由工具关闭；
- 不接受 `Arm`、backend 或其他运动控制对象。

### 6.2 探测单个 ID

```python
info = tool.probe(device_id=3, role=DeviceRole.J3)
```

```python
def probe(
    self,
    device_id: int,
    *,
    role: DeviceRole = DeviceRole.UNKNOWN,
    timeout: float | None = None,
) -> CanDeviceInfo:
    ...
```

流程：

1. 向 `0x7FF` 发送目标 ESC ID 的定向参数请求；
2. 接收并校验对应 MST ID 响应；
3. 验证 `MST_ID == ESC_ID + 0x10`；
4. 读取 `HW_VER`、`SW_VER`、`SUB_VER` 和 `SN`；
5. 返回明确状态，不将超时与非法响应混为一类。

### 6.3 整机诊断

```python
report = tool.diagnose_arm(
    model="A1R",
    include_gripper="auto",
)
```

```python
def diagnose_arm(
    self,
    model: str,
    *,
    include_gripper: bool | str = "auto",
    timeout_per_device: float = 0.1,
) -> ArmDiagnosticReport:
    ...
```

诊断固定检查 `J1..J7`：

- 每个目标 ESC ID 是否响应；
- 响应 CAN ID 是否为对应 MST ID；
- 设备回读的 ESC/MST ID 是否符合标准布局；
- 版本和序列号寄存器是否可读；
- 是否存在异常响应；
- 是否有设备超时。

`include_gripper`：

- `"auto"`：探测 `0x08/0x18`，不存在时不判整机失败；
- `True`：要求夹爪存在并通信正常；
- `False`：不探测夹爪。

整机诊断只读，不使能、失能或移动电机。

### 6.4 读取指定设备信息

```python
info = tool.read_device_info(role=DeviceRole.J4)
```

```python
def read_device_info(
    self,
    role: DeviceRole,
    *,
    timeout: float | None = None,
) -> CanDeviceInfo:
    ...
```

角色自动映射到标准设备 ID，不要求调用者重复输入 ESC/MST ID。

### 6.5 修改单个设备 ID（高级调试）

```python
result = tool.change_device_id(
    current_device_id=0x03,
    new_device_id=0x20,
    confirm=True,
)
```

```python
def change_device_id(
    self,
    current_device_id: int,
    new_device_id: int,
    *,
    confirm: bool = False,
    verify: bool = True,
) -> ReplacementResult:
    ...
```

行为：

1. 自动推导旧、新 MST ID；
2. 读取并保存设备序列号、版本和旧 ID；
3. 检查新 ESC/MST ID 是否已占用；
4. 默认要求总线上只有一个可管理设备；
5. 确认目标设备处于失能状态；
6. 没有 `confirm=True` 时只返回预检查结果；
7. 发送原子 ID 修改命令；
8. 使用新 ID 重新探测并核对序列号、版本和 ID 关联；
9. 明确标记“当前会话验证成功”与“断电持久化尚未验证”的区别。

协议规定 `SET_ID` 保存后在重启时生效，但没有提供独立 ACK 或持久化状态查询。实测电机在收到命令后仍使用旧 ID，断电重启后才切换到新 ID。因此工具不能仅凭命令发送就声称修改已经持久化：`persisted` 在当前会话保持 `False`，`reboot_required` 保持 `True`；维护人员必须断电重启后再次运行 `info` 完成最终确认。

如果旧 ID 属于标准 A1 布局，或新 ID 占用 `0x01..0x08` 标准范围，结果和 CLI 必须显示对应角色及布局影响。高级接口允许将设备临时改离标准布局，但不能静默执行。

ID 修改命令本身不携带旧设备 ID，属于广播管理命令，因此写入时必须使用隔离总线。即使是高级调试模式，也不能在连接多个设备的完整机械臂总线上执行。

### 6.6 准备替换电机

假设替换电机当前为出厂 ID `0x01`，要安装到 J3：

```python
result = tool.prepare_replacement(
    role=DeviceRole.J3,
    current_device_id=0x01,
    confirm_isolated_device=True,
)
```

```python
def prepare_replacement(
    self,
    role: DeviceRole,
    *,
    current_device_id: int | None = None,
    confirm_isolated_device: bool = False,
    verify: bool = True,
) -> ReplacementResult:
    ...
```

行为：

1. 扫描管理范围，确认总线上只存在一个设备；
2. 如果未指定 `current_device_id`，使用唯一发现设备；
3. 读取并保存设备序列号和旧版本；
4. 确认设备失能；
5. 根据角色确定目标 ID，例如 `J3 → ESC 0x03 / MST 0x13`；
6. 要求 `confirm_isolated_device=True`；
7. 发送原子 ID 修改命令；
8. 提示需要重启后确认持久化；
9. 通过目标 ID 重新探测；
10. 核对序列号、版本和 ID 关联。

如果总线上发现多个设备，必须拒绝写入。不能因为目标 ID 当前未响应，就假定完整机械臂上不存在该设备。

夹爪替换可以使用同一接口：

```python
tool.prepare_replacement(
    role=DeviceRole.GRIPPER,
    current_device_id=0x01,
    confirm_isolated_device=True,
)
```

电机和 Onero 自研夹爪可以共用设备管理及 ID 设置流程，但运动控制协议和固件镜像仍分别处理。

## 7. CLI 设计

最终注册短命令：

```toml
[project.scripts]
onero-can = "onero_sdk.tools.can_admin:main"
```

备用入口：

```bash
python -m onero_sdk.tools.can_admin
```

### 7.1 查看标准布局

```bash
onero-can layout --profile a1
```

输出：

```text
ROLE     ESC_ID  MST_ID  REQUIRED
J1       0x01    0x11    yes
J2       0x02    0x12    yes
J3       0x03    0x13    yes
J4       0x04    0x14    yes
J5       0x05    0x15    yes
J6       0x06    0x16    yes
J7       0x07    0x17    yes
gripper  0x08    0x18    no
```

### 7.2 整机诊断

```bash
onero-can diagnose-arm --channel can0 --model A1R
```

要求夹爪：

```bash
onero-can diagnose-arm \
  --channel can0 \
  --model A1R \
  --require-gripper
```

表格输出示例：

```text
ROLE     ESC   MST   HW   SW   SUB  SERIAL    STATUS
J1       0x01  0x11  3    42   1    00123001  OK
J2       0x02  0x12  3    42   1    00123002  OK
J3       0x03  0x13  -    -    -    -         TIMEOUT
J4       0x04  0x14  3    42   1    00123004  OK
J5       0x05  0x15  2    39   0    00123005  OK
J6       0x06  0x16  2    39   0    00123006  OK
J7       0x07  0x17  2    39   0    00123007  OK
gripper  0x08  0x18  -    -    -    -         NOT_INSTALLED

Required devices: FAILED
Reason: J3 did not respond
```

支持 JSON：

```bash
onero-can diagnose-arm --channel can0 --model A1R --json
```

### 7.3 查询单个角色

```bash
onero-can info --channel can0 --role J3
onero-can info --channel can0 --role gripper
```

不要求用户输入 ESC ID 和 MST ID。

### 7.4 修改单个设备 ID（高级调试）

默认预检查：

```bash
onero-can set-id \
  --channel can0 \
  --id 0x03 \
  --new-id 0x20
```

实际执行：

```bash
onero-can set-id \
  --channel can0 \
  --id 0x03 \
  --new-id 0x20 \
  --confirm-isolated-device
```

执行 ID 修改时，目标设备必须单独连接到该 CAN 通道。由于协议的原子 `SET_ID` 帧不包含旧设备 ID，不能提供共享总线写入选项，否则同一总线上的多个兼容设备可能同时修改 ID。

布局影响提示示例：

```text
WARNING: ID 0x03 is the standard A1 J3 role.
Changing it to 0x20 will make the current A1 model configuration unable to reach J3.
Use prepare-replacement --role J3 when preparing a replacement motor.
```

### 7.5 准备替换电机

替换设备必须单独连接到该 CAN 通道：

```bash
onero-can prepare-replacement \
  --channel can0 \
  --role J3
```

默认只进行预检查：

```text
Isolated device found:
  current ID: 0x01 / MST 0x11
  serial:     00990003
  firmware:   HW=3 SW=42 SUB=1

Target role:
  J3
  target ID:  0x03 / MST 0x13

No changes were made.
Re-run with --confirm-isolated-device to apply.
```

实际执行：

```bash
onero-can prepare-replacement \
  --channel can0 \
  --role J3 \
  --confirm-isolated-device
```

如果替换电机当前 ID 已知，也可指定：

```bash
onero-can prepare-replacement \
  --channel can0 \
  --role J3 \
  --current-id 0x01 \
  --confirm-isolated-device
```

`prepare-replacement` 子命令不接受 `--new-id`，目标 ID 只能通过 `--role J1..J7|gripper` 选择；需要任意单设备 ID 调试时使用独立的 `set-id` 子命令。

### 7.6 安装后验证

完成物理安装后：

```bash
onero-can diagnose-arm --channel can0 --model A1R
```

工具应特别显示替换角色的序列号和版本，方便确认新电机已安装且通信正常。

## 8. 电机与夹爪能否共用

### 8.1 可以共用

A1 关节电机与 `OneroGripper` 可以共用：

- 定向设备探测；
- ESC/MST ID 读取与关联验证；
- `HW_VER`、`SW_VER`、`SUB_VER`、`SN` 读取；
- 原子 ID 修改；
- 参数保存和修改后验证；
- 替换设备准备流程。

### 8.2 不共用

- 运动控制帧和状态解析；
- 机械参数和控制增益；
- 固件镜像；
- 未确认的 Bootloader 流程；
- `OmniPickerGripper`；
- 触觉传感器的独立节点管理。

设备管理协议可以共用，不代表电机和夹爪可以使用同一固件文件。

## 9. 并发与安全

### 9.1 独占 CAN 通道

诊断和替换准备期间，不应运行：

- `Arm` 控制程序；
- Debug UI；
- ROS/MoveIt 控制节点；
- 其他 CAN 管理工具；
- `candump` 以外会发送帧的程序。

CLI 应使用通道文件锁，例如：

```text
/tmp/onero-can-can0.lock
```

文件锁只能限制遵守同一约定的 SDK 程序，不能代替现场操作规程。

### 9.2 只读诊断

`diagnose-arm` 和 `info`：

- 不发送运动目标；
- 不使能电机；
- 不自动失能电机；
- 当前首版只读取管理寄存器，不额外查询或报告运行态的使能状态。

### 9.3 替换设备写入

`prepare-replacement`：

- 要求隔离设备；
- 要求设备失能；
- 要求明确确认；
- 修改后验证序列号、版本和 ID 关联；
- 不把当前会话内立即生效误报为已经断电持久化；
- 验证失败时明确报告“命令可能已经生效”；
- 不自动批量修改多个设备。

## 10. 退出码

| 退出码 | 含义 |
|---:|---|
| 0 | 成功，或写操作 dry-run/目标 ID 已经正确而无需修改 |
| 2 | CLI 参数错误 |
| 3 | CAN 接口不可用 |
| 4 | 必需设备缺失或超时 |
| 5 | ID 关联或重复响应异常 |
| 6 | 替换设备未失能或总线上存在多个设备 |
| 7 | ID 修改已发送但验证失败 |
| 8 | 协议响应无效或版本不可读 |
| 9 | 固件升级失败，预留 |

夹爪为可选时，未安装夹爪不影响退出码；使用 `--require-gripper` 后，夹爪缺失返回 4。

## 11. 测试要求

### 11.1 协议测试

- `GET_ID` 编码为 DLC 4：`55 00 00 AA`；
- `SET_ID` 校验 ID 范围和关联关系；
- 参数响应校验 ESC ID、命令、RID 和 MST ID；
- 版本及序列号按无符号整数解析；
- 截断帧、错误命令、错误 RID 和非目标帧必须拒绝。

### 11.2 整机诊断测试

- J1-J7 全部正常；
- 单关节超时；
- 多关节超时；
- MST ID 不匹配；
- 版本寄存器不可读；
- 总线存在无关帧；
- 可选夹爪不存在；
- 必需夹爪不存在；
- JSON 输出稳定。

### 11.3 单设备 ID 修改测试

- 默认隔离总线修改单个设备；
- 多设备总线必须拒绝写入；
- 新 ESC ID 已占用；
- 新 MST ID 已占用；
- 从标准角色改离标准布局时产生警告；
- 将设备恢复到标准角色 ID；
- 修改已发送但新旧 ID 均无法响应；
- 修改后序列号或版本不一致；

### 11.4 替换流程测试

- 总线上只有一个替换电机；
- 自动发现替换电机当前 ID；
- 指定替换电机当前 ID；
- 总线上存在多个设备时拒绝写入；
- 替换设备已使能时拒绝写入；
- 修改为 J1-J7 各标准 ID；
- 修改为夹爪标准 ID；
- 修改后序列号一致；
- 新 ID 验证失败；
- 调用方 transport 不被关闭。

## 12. 当前实现状态与已知限制

当前代码已实现首期诊断、隔离设备改 ID 和 CLI，但以下边界必须明确：

- 写 ID 前使用广播 `GET_ID` 收集管理响应；只有收到恰好一个合法响应并且 ID 与目标一致时才允许继续，避免两个同 ID 设备被误判为单设备。
- 某些固件会立即使用新 ID，另一些已验证固件会继续使用旧 ID，直到断电重启。工具同时识别这两种情况，但都不会在重启验证前声称已经持久化。
- 修改后的“已验证”仅表示当前会话中，新 ID 下的序列号、固件版本和 ID 关联与修改前一致；不表示断电后仍然保存。序列号为 `0` 视为未烧录，不能作为写 ID 后的唯一身份凭据。
- 参数读取层目前仍会把部分格式错误的单帧响应表现为“未读取到”。后续应将超时、截断帧、错误 RID 和重复参数响应拆成结构化结果。
- 夹爪 ID 写入依赖其同时支持通用管理寄存器和 MIT 电机反馈状态。正式用于生产前，应在目标夹爪固件上确认失能状态编码与电机一致。
- 文件锁只能避免其他 `onero-can` 进程并发访问，无法阻止 `Arm`、Debug UI、ROS 节点或其他 CAN 程序发送帧。

## 13. 首期交付范围

首期实现：

1. 修正设备管理协议编解码和响应校验；
2. 实现单设备 `probe()`；
3. 实现 `diagnose_arm()`，检查 J1-J7 和可选夹爪；
4. 读取硬件版本、软件版本、子版本和序列号；
5. 实现单设备 `change_device_id()` 和隔离替换设备的 `prepare_replacement()`；
6. 实现 `layout`、`info`、`diagnose-arm`、`set-id`、`prepare-replacement` CLI；
7. 添加通道锁、JSON 输出、稳定退出码和模拟 transport 测试；
8. 添加电机替换操作说明和安装后验收步骤。

暂不实现：

- 持久化自定义 A1 布局配置；
- 完整机械臂在线批量修改 ID；
- 自定义关节 ID 映射；
- 固件升级；
- OmniPicker 管理；
- 触觉传感器独立扫描；
- 在 `Arm` 或 Debug UI 中直接暴露维护写操作。
