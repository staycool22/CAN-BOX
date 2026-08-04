# 通信诊断模块使用说明

本文说明 `tzcan/diagnostics` 的定位、核心对象、接入方式、常见输出以及如何做开发回归。

适用范围：

- Linux / WSL + `socketcan`
- `TZUSB2CAN`
- 当前重点验证场景：`moteus`（CAN-FD）

## 1. 模块定位

通信诊断模块用于回答两个问题：

- 当前 CAN 通信是否健康
- 如果不健康，应该先查什么

这层能力的目标不是替代协议层，而是在底层收发链路之上统一提供：

- 结构化快照
- 链路状态与错误统计
- 频率与抖动统计
- 按 CAN ID 聚合统计
- 中文诊断结论
- 结构化日志输出

## 2. 核心对象

核心对象有 3 个：

- `DiagnosticsHub`
  - 诊断中枢，负责聚合 TX/RX、错误帧、链路状态和 GUI 统计
- `DiagnosticsSnapshot`
  - 一次结构化快照，支持 `to_dict()` 和 `summary_text()`
- `evaluate()`
  - 规则引擎入口，根据快照生成 `findings`

最常用调用方式：

```python
from tzcan import CANMessageTransmitter

TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN",
    diagnostics=True,
    baud_rate=1_000_000,
    dbit_baud_rate=5_000_000,
    channels=[0],
    backend="socketcan",
    fd=True,
)

try:
    snap = m_dev["diagnostics"].snapshot()
    print(snap.to_dict())
    print(snap.summary_text())
finally:
    TX.close_can_device(m_dev)
```

## 3. 三种接入方式

### 3.1 固定开启：`diagnostics=True`

适合代码里长期开启诊断。

```python
TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN",
    diagnostics=True,
    baud_rate=1_000_000,
    dbit_baud_rate=5_000_000,
    channels=[0],
    backend="socketcan",
    fd=True,
)

snap = m_dev["diagnostics"].snapshot()
print(snap.summary_text())
```

特点：

- 使用方只在 `open()` 增加一个参数
- 协议层收发代码不用改

### 3.2 临时开关：`TZCAN_DIAG=1`

适合现场排查或不想改脚本时快速启用。

```bash
TZCAN_DIAG=1 python3 tests/test_tzcan_moteus_hw.py \
  --iface 0 --backend socketcan --can-br 1m --fd-dbr 5m \
  --servo-id 1 --mode query --duration 3 --freq 10
```

特点：

- 现有脚本一行不改
- 退出时自动输出诊断摘要

### 3.3 临时包装：`observe(TX(bus))`

适合不想动 `open()`、只想给某个传输器实例临时加诊断时使用。

```python
from tzcan import CANMessageTransmitter
from tzcan.diagnostics import DiagnosticsHub, observe

TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN",
    baud_rate=1_000_000,
    dbit_baud_rate=5_000_000,
    channels=[0],
    backend="socketcan",
    fd=True,
)

bus = m_dev["buses"][0]
hub = DiagnosticsHub(
    backend="socketcan",
    channels=[0],
    channel_names={0: "can0"},
    iface_map={0: "can0"},
    arb_rate=1_000_000,
    data_rate=5_000_000,
)

tx = observe(TX(bus), hub=hub)
```

特点：

- 只多加一个 `observe(...)`
- 适合临时接入和演示

## 4. 快照结构

`snapshot().to_dict()` 返回字典，顶层结构示例：

```json
{
  "backend": "socketcan",
  "is_connected": true,
  "channels": {
    "0": {
      "link_state": "error_active",
      "rx_count": 20,
      "tx_count": 20,
      "rx_fps": 9.0,
      "tx_fps": 9.0,
      "bus_load_pct": 0.15,
      "error_frame_count": 0,
      "bus_off_count": 0,
      "restart_count": 0,
      "tx_target_hz": null,
      "tx_achieved_hz": 9.0,
      "tx_jitter_ms": 0.12,
      "per_id": {
        "256": {
          "rx_count": 20,
          "rx_fps": 9.0,
          "last_gap_s": 0.10,
          "mean_period_ms": 100.8,
          "jitter_ms": 0.11,
          "dlc_last": 32
        }
      }
    }
  },
  "findings": [
    {
      "severity": "ok",
      "code": "ALL_OK",
      "message": "通信正常"
    }
  ]
}
```

重点字段说明：

- `channels[ch].link_state`
  - 当前链路状态，如 `error_active`、`error_passive`、`bus_off`
- `channels[ch].error_frame_count`
  - 接收路径检测到的错误帧数量
- `channels[ch].tx_target_hz`
  - 目标发送频率
- `channels[ch].tx_achieved_hz`
  - 实际达成频率
- `channels[ch].tx_jitter_ms`
  - 发送周期抖动
- `channels[ch].per_id`
  - 按实际 CAN 仲裁 ID 聚合统计

## 5. 常见诊断结论

当前已实现的主要 finding 包括：

- `ALL_OK`
  - 通信正常
- `NO_RX`
  - 通道收不到任何数据
- `NO_RX_FOR_ID`
  - 指定设备无应答
- `ERROR_FRAMES`
  - 检测到错误帧
- `BUS_OFF`
  - 进入 Bus-Off
- `ERROR_PASSIVE`
  - 总线错误偏多
- `HIGH_LOAD`
  - 总线负载过高
- `FREQ_UNDERSHOOT`
  - 发送频率未达标

常见输出示例：

```text
通信诊断：1 个通道在线，未发现明显异常
[ok] 通信正常
```

```text
通信诊断：存在 1 个错误，首个问题：通道 0 收不到任何数据
[error] 通道 0 收不到任何数据 - 检查接线、对端供电、波特率是否一致
```

## 6. 测试脚本

本仓库提供统一脚本：

```bash
python3 tools/diagnostics_demo.py --help
```

当前支持的测试场景：

- `ok`
  - 正常通信，验证 `ALL_OK`
- `no-rx`
  - 收不到任何数据，验证 `NO_RX`
- `wrong-id`
  - 指定设备无应答，验证 `NO_RX_FOR_ID`
- `multi-id`
  - 多设备混跑，验证 `per_id` 聚合
- `freq`
  - 周期发送与频率统计，验证 `tx_target_hz / tx_achieved_hz / tx_jitter_ms`

示例：

```bash
python3 tools/diagnostics_demo.py --scenario ok --servo-id 1 --json
```

```bash
python3 tools/diagnostics_demo.py --scenario wrong-id --servo-id 30 --json
```

```bash
python3 tools/diagnostics_demo.py --scenario multi-id --servo-ids 31,32,33,34,35,36 --json
```

```bash
python3 tools/diagnostics_demo.py --scenario freq --servo-id 1 --target-hz 200 --duration 5 --json
```

## 7. 开发回归测试

除测试脚本外，仓库里还保留了若干 `pytest` 测试，用于保护核心逻辑不被后续改坏：

- `tests/test_diagnostics_models.py`
- `tests/test_diagnostics_rules.py`
- `tests/test_socketcan_stats_parse.py`
- `tests/test_diagnostics_instrument.py`
- `tests/test_diagnostics_logging.py`

推荐执行方式：

```bash
pytest tests/test_diagnostics_models.py \
       tests/test_diagnostics_rules.py \
       tests/test_socketcan_stats_parse.py \
       tests/test_diagnostics_instrument.py \
       tests/test_diagnostics_logging.py
```

如果你的环境里暂时没有 `pytest`，至少可以先做语法检查：

```bash
python3 -m py_compile \
  tzcan/diagnostics/models.py \
  tzcan/diagnostics/rules.py \
  tzcan/diagnostics/hub.py \
  tzcan/diagnostics/instrument.py \
  tzcan/diagnostics/link_readers/socketcan.py \
  tzcan/diagnostics/logging_setup.py
```

## 8. 当前限制

- `TEC/REC` 是否可读，取决于当前驱动和 `ip link` 输出格式


