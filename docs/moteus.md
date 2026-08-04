# moteus 协议接口文档：`tzcan/protocols/moteus.py`

本文档说明 `can-box` 中新增的 moteus 协议适配层接口，便于调用方直接在 `TZCAN` 上通过 CAN-FD 控制 moteus 电机控制器。

目标文件：

- `tzcan/protocols/moteus.py`

相关测试脚本：

- `tests/test_tzcan_moteus_hw.py`
- `tests/test_tzcan_moteus_hold_multi.py`

## 作用范围

`tzcan/protocols/moteus.py` 的定位是：

- 负责 **moteus 主机侧 CAN-FD 协议编解码**
- 负责 **仲裁 ID 生成**
- 负责 **命令打包**
- 负责 **回包解析**
- 提供面向 `can-box` 的简化控制接口

## 前置条件

使用前请确认：

- 硬件链路正常
- 使用的是 **CAN-FD**
- `socketcan` 已配置为 FD 模式
- 仲裁段/数据段波特率与设备一致

Linux 示例：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up
```

moteus 配置：

- 仲裁段：`1M`
- 数据段：`5M`

## 模块导入

最常见的导入方式：

```python
from tzcan.protocols.moteus import MoteusController
```

如果需要更底层的协议对象：

```python
from tzcan.protocols.moteus import (
    MoteusController,
    MoteusCAN,
    Mode,
    Register,
    QueryResolution,
    PositionResolution,
    CurrentResolution,
    make_arbitration_id,
    parse_frame,
    parse_reply,
    parse_message,
)
```

## 核心类

### `MoteusController`

主协议类，继承自 `CANProtocolBase`，用于：

- 构造 moteus CAN-FD 命令
- 发送命令
- 接收并解析回复

别名：

- `MoteusCAN = MoteusController`

构造参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `transmitter` | 无 | 已打开的 `TZCAN` 通道对象，一般来自 `TX(m_dev["buses"][iface])` |
| `servo_id` | `1` | 目标 moteus 设备 ID |
| `source_id` | `0` | 主机源 ID，用于生成回包匹配地址 |
| `can_prefix` | `0` | 可选 CAN 前缀 |
| `query_resolution` | `QueryResolution()` | 默认查询项配置 |
| `position_resolution` | `PositionResolution()` | 位置模式命令字段编码精度 |
| `current_resolution` | `CurrentResolution()` | 电流模式命令字段编码精度 |

示例：

```python
from tzcan import CANMessageTransmitter
from tzcan.protocols.moteus import MoteusController

TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN",
    baud_rate=1_000_000,
    dbit_baud_rate=5_000_000,
    channels=[0],
    backend="socketcan",
    fd=True,
)

try:
    bus = m_dev["buses"][0]
    ctrl = MoteusController(TX(bus), servo_id=1, source_id=0)
finally:
    TX.close_can_device(m_dev)
```

### `MoteusCommand`

协议层生成的单条命令对象，包含：

- `arbitration_id`
- `data`
- `is_extended_id`
- `is_fd`
- `bitrate_switch`

常用于：

- 先离线构造命令
- 再统一调用 `send_command()`

### `MoteusResult`

解析回包后的结果对象，包含：

- `id`：回复来源设备 ID
- `arbitration_id`
- `values`：解析后的寄存器字典
- `data`：原始 payload

最常见读取方式：

```python
servo_id, result = ctrl.query(timeout=0.1)
if result is not None:
    pos = result.values.get(Register.POSITION)
```

## 重要枚举与数据结构

### `Mode`

常用模式：

| 名称 | 值 | 含义 |
|------|----|------|
| `STOPPED` | `0` | 停止 |
| `CURRENT` | `9` | 电流模式 |
| `POSITION` | `10` | 位置模式 |
| `TIMEOUT` | `11` | 看门狗超时 |

### `Register`

常用寄存器：

| 名称 | 说明 |
|------|------|
| `MODE` | 当前模式 |
| `POSITION` | 当前位置 |
| `VELOCITY` | 当前速度 |
| `TORQUE` | 当前力矩 |
| `Q_CURRENT` | q 轴电流 |
| `D_CURRENT` | d 轴电流 |
| `VOLTAGE` | 母线电压 |
| `TEMPERATURE` | 温度 |
| `FAULT` | 故障码 |
| `COMMAND_POSITION` | 位置目标 |
| `COMMAND_VELOCITY` | 速度目标 |
| `COMMAND_Q_CURRENT` | q 轴电流目标 |
| `COMMAND_D_CURRENT` | d 轴电流目标 |

### `QueryResolution`

用于定义默认查询哪些字段，以及它们采用什么分辨率编码。

默认常见项：

- `mode`
- `position`
- `velocity`
- `torque`
- `voltage`
- `temperature`
- `fault`

如果想额外读取 `q_current` / `d_current`：

```python
from tzcan.protocols.moteus import F32, QueryResolution

query_resolution = QueryResolution(q_current=F32, d_current=F32)
ctrl = MoteusController(tx, servo_id=1, query_resolution=query_resolution)
```

### `PositionResolution`

定义位置模式命令里各字段的编码精度，适用于：

- `position`
- `velocity`
- `feedforward_torque`
- `kp_scale`
- `kd_scale`
- `maximum_torque`
- `watchdog_timeout`
- `velocity_limit`
- `accel_limit`

### `CurrentResolution`

定义电流模式中：

- `q_current`
- `d_current`

的编码精度。

## ID 编码规则

本模块使用 moteus 的 CAN arbitration id 编码方式。

辅助函数：

- `make_arbitration_id(destination, source=0, reply_required=False, can_prefix=0)`

参数含义：

- `destination`：目标设备 ID，也就是 `servo_id`
- `source`：主机源 ID，也就是 `source_id`
- `reply_required`：是否要求设备回包
- `can_prefix`：可选高位前缀

调用方通常不需要手动拼接，`MoteusController` 会自动处理。

## 主要接口

### 查询接口

#### `make_query(query_override=None)`

构造一条查询命令，但**不发送**。

返回：

- `MoteusCommand`

#### `send_query(query_override=None)`

发送查询命令，不等待解析回复。

返回：

- `bool`

#### `query(query_override=None, timeout=0.1)`

发送查询命令，并等待解析回复。

返回：

- `(servo_id, result)`

其中：

- `servo_id`：回复来源设备 ID
- `result`：`MoteusResult` 或 `None`

示例：

```python
servo_id, result = ctrl.query(timeout=0.1)
if result is not None:
    print(result.values.get(Register.POSITION))
```

### 停止接口

#### `make_stop(query=False, query_override=None)`

构造停止命令，不发送。

#### `send_stop(query=False, query_override=None)`

发送停止命令。

#### `set_stop(query=False, query_override=None, timeout=0.1)`

发送停止命令；若 `query=True`，则同步等待回包。

返回：

- `query=False` 时返回 `bool`
- `query=True` 时返回 `(servo_id, result)`

### 位置模式接口

#### `make_position(...)`

构造位置模式命令，不发送。

常用参数：

| 参数 | 说明 |
|------|------|
| `position` | 目标位置，单位 `rev` |
| `velocity` | 目标速度/轨迹速度，单位 `rev/s` |
| `feedforward_torque` | 前馈力矩，单位 `Nm` |
| `kp_scale` | 位置环比例缩放 |
| `kd_scale` | 速度环比例缩放 |
| `maximum_torque` | 最大力矩限制 |
| `stop_position` | 停止边界位置 |
| `watchdog_timeout` | 看门狗超时，单位 `s` |
| `velocity_limit` | 轨迹速度上限 |
| `accel_limit` | 轨迹加速度上限 |
| `query` | 是否附带查询回包 |

补充说明：

- `position` 使用的是 **输出端位置**
- 若 `position = math.nan`，表示“以当前时刻位置为参考”
- 想要“当前位置保持”，常用：
  - `position = math.nan`
  - `velocity = 0`

#### `send_position(**kwargs)`

发送位置模式命令，不等待回包。

返回：

- `bool`

#### `set_position(timeout=0.1, **kwargs)`

发送位置模式命令；若 `query=True`，则同步等待回包。

返回：

- `query=False` 时返回 `bool`
- `query=True` 时返回 `(servo_id, result)`

示例：目标位置控制

```python
servo_id, result = ctrl.set_position(
    position=0.1,
    velocity=0.0,
    watchdog_timeout=0.5,
    query=True,
    timeout=0.1,
)
```

示例：当前位置保持

```python
import math

ctrl.set_position(
    position=math.nan,
    velocity=0.0,
    watchdog_timeout=0.5,
    query=False,
)
```

### 电流模式接口

#### `make_current(d_A=None, q_A=None, query=False, query_override=None)`

构造电流模式命令，不发送。

参数：

| 参数 | 说明 |
|------|------|
| `q_A` | q 轴电流目标，单位 `A` |
| `d_A` | d 轴电流目标，单位 `A` |
| `query` | 是否附带查询回包 |

注意：

- 电流命令寄存器块顺序是 **Q 再 D**
- 这也是当前实现里特别显式处理的地方

#### `send_current(**kwargs)`

发送电流模式命令，不等待回包。

#### `set_current(timeout=0.1, **kwargs)`

发送电流模式命令；若 `query=True`，则同步等待回包。

返回规则与 `set_position()` 相同。

示例：

```python
servo_id, result = ctrl.set_current(
    q_A=0.3,
    d_A=0.0,
    query=True,
    timeout=0.1,
)
```

### 诊断流接口

诊断流是 moteus 官方提供的一条基于 CAN-FD 的“文本命令通道”。

适合：

- 读取配置：`conf get ...`
- 修改配置：`conf set ...`
- 调试/标定阶段下发 PID 常数

不适合：

- 高频实时闭环控制
- 在控制循环里持续高频修改 `kp/kd`

如果只是想在运行时调整控制刚度或阻尼，仍建议优先使用：

- `set_position(..., kp_scale=...)`
- `set_position(..., kd_scale=...)`

#### `make_diagnostic_write(data, channel=1)`

构造一条诊断流写入命令，不发送。

#### `make_diagnostic_read(max_length=48, channel=1)`

构造一条诊断流轮询命令，不发送。

#### `diagnostic_write(data, channel=1)`

发送一段诊断流数据。

#### `diagnostic_read(max_length=48, channel=1, timeout=0.1)`

轮询并读取一段诊断流返回数据。

返回：

- `(servo_id, data)`

其中 `data` 为 `bytes`。

#### `DiagnosticStream`

同步诊断流封装，提供更接近官方 `Stream` 的命令式接口。

常用方法：

- `write_message(...)`
- `readline()`
- `command(...)`
- `flush_read()`
- `stop_telemetry()`

示例：读取位置环 `kp`

```python
from tzcan.protocols.moteus import DiagnosticStream

stream = DiagnosticStream(ctrl, channel=1)
stream.stop_telemetry()
kp = stream.command(b"conf get servo.pid_position.kp", allow_any_response=True)
print(kp.decode("utf8").strip())
```

#### `get_config(path, ...)`

读取单个配置项，返回字符串。

示例：

```python
kp = ctrl.get_config("servo.pid_position.kp", stop_telemetry=True)
print(kp)
```

#### `set_config(path, value, ...)`

写入单个配置项。

示例：

```python
ctrl.set_config("servo.pid_position.kp", 4.0, stop_telemetry=True)
```

#### `set_pid_position(kp=None, ki=None, kd=None, ilimit=None, ...)`

通过诊断流批量修改：

- `servo.pid_position.kp`
- `servo.pid_position.ki`
- `servo.pid_position.kd`
- `servo.pid_position.ilimit`

示例：

```python
ctrl.set_pid_position(
    kp=4.0,
    ki=0.0,
    kd=0.1,
    ilimit=0.5,
    stop_telemetry=True,
)
```

#### `set_pid_dq(kp=None, ki=None, kd=None, ...)`

通过诊断流批量修改：

- `servo.pid_dq.kp`
- `servo.pid_dq.ki`
- `servo.pid_dq.kd`

示例：

```python
ctrl.set_pid_dq(
    kp=0.05,
    ki=30.0,
    stop_telemetry=True,
)
```

## 回包解析接口

### `parse_frame(data)`

将原始 moteus payload 拆解为一系列子帧。

适合：

- 调试编码是否正确
- 分析寄存器写入顺序

### `parse_reply(data)`

把原始回复 payload 解析成寄存器字典：

- 返回 `Dict[int, Any]`

### `parse_message(message_or_arbitration_id, data=None)`

把完整 CAN 消息解析成 `MoteusResult`。

支持两种输入形式：

- `parse_message(msg)`
- `parse_message(arbitration_id, data)`

## 返回值约定

这个模块有两类常见调用风格：

### 仅发送，不要回包

例如：

```python
ok = ctrl.set_position(position=0.1, velocity=0.0, query=False)
```

返回：

- `bool`

### 发送并同步读取反馈

例如：

```python
servo_id, result = ctrl.set_position(
    position=0.1,
    velocity=0.0,
    query=True,
    timeout=0.1,
)
```

返回：

- `(servo_id, result)`

调用方要特别注意：

- `query=False` 与 `query=True` 的返回类型**不同**

## 典型使用流程

### 最小查询

```python
from tzcan import CANMessageTransmitter
from tzcan.protocols.moteus import MoteusController, Register

TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN",
    baud_rate=1_000_000,
    dbit_baud_rate=5_000_000,
    channels=[0],
    backend="socketcan",
    fd=True,
)

try:
    ctrl = MoteusController(TX(m_dev["buses"][0]), servo_id=1)
    servo_id, result = ctrl.query(timeout=0.1)
    if result is not None:
        print(result.values.get(Register.POSITION))
finally:
    TX.close_can_device(m_dev)
```

### 位置保持

```python
import math

ctrl.set_position(
    position=math.nan,
    velocity=0.0,
    watchdog_timeout=0.5,
    query=False,
)
```

### 多设备保持

参考：

- `tests/test_tzcan_moteus_hold_multi.py`

建议流程：

1. 先对每台设备执行 `query()`
2. 记录当前位置
3. 周期性发送固定 `position`
4. 退出时发送 `stop`

## 与测试脚本的对应关系

| 文件 | 用途 |
|------|------|
| `tests/test_tzcan_moteus_hw.py` | 单设备硬件联调脚本，支持 `query/stop/position/velocity/current` |
| `tests/test_tzcan_moteus_hold_multi.py` | 多设备位置保持/混合控制脚本 |

## 使用建议

- `query` 模式适合做链路验证
- `stop` 模式适合安全停机
- `position` 模式适合关节保持、位置控制
- `velocity` 模式建议通过 `set_position(position=NaN, velocity=...)` 实现
- `current` 模式更底层，空载下容易持续加速，建议短时测试并自动 `stop`

## 注意事项

- moteus 使用 **CAN-FD**
- `source_id` 是主机源 ID，不是设备 ID
- `servo_id` 才是目标设备 ID
- 多设备使用时，通常：
  - 每台设备一个 `MoteusController`
  - 共用同一物理总线 `bus`
  - `servo_id` 不同
  - `source_id` 可相同

## 相关文件

| 路径 | 说明 |
|------|------|
| `tzcan/protocols/moteus.py` | moteus 协议实现 |
| `tests/test_tzcan_moteus_hw.py` | 单设备联调 |
| `tests/test_tzcan_moteus_hold_multi.py` | 多设备控制 |
