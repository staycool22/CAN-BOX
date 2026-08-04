# CAN-BOX / TZCAN

**TZCAN** 是一款 USB 转 CAN 适配器（USB-to-CAN），提供一或多路 CAN/CAN FD 物理接口，通过 USB 连接至 PC。本项目是其跨平台 Python 驱动与上位机工具包，底层封装 `python-can`，支持 Linux/WSL 和 Windows。

### 硬件与驱动对应关系

| 操作系统 | `backend` 参数 | 驱动原理 | FD 支持 |
|---|---|---|---|
| Linux / WSL | `socketcan` | 内核将 USB 设备枚举为网络接口（`can0`、`can1` …），需 `ip link` 配置波特率 | ✓ |
| Windows | `candle` | 基于 `candle-api==0.0.9` 的自研 `TZCandleBus`，波特率由 `init_can_device` 直接下发 | ✓ |
| Windows / Linux | `gs_usb` | GS\_USB 协议驱动（兼容 CANable 等），CAN 2.0 only | ✗ |

同一块硬件在 Linux 上用 `backend="socketcan"`，在 Windows 上用 `backend="candle"`。
多路设备（如双通道 TZCAN）在 candle 模式下共享一个 `TZCandleBus` 对象（每物理通道一个接收线程汇入同一队列）；在 socketcan 模式下每路独立为一个网络接口。

## 文档

| 文档 | 内容 |
|---|---|
| **[docs/usage.md](docs/usage.md)** | 完整用法指南：单/多通道、CAN FD、VESC 协议、ETHCAN、API 速查 |
| **[docs/quick_start.md](docs/quick_start.md)** | backend 快速开始：各 backend 对应系统、依赖、前置条件与快速验证 |
| **[docs/diagnostics_module.md](docs/diagnostics_module.md)** | 通信诊断模块说明：快照结构、三种接入方式、常见诊断结论、演示脚本与回归测试 |
| **[docs/signal_plot.md](docs/signal_plot.md)** | GUI 信号解析与绘图：可视化定义协议（含多段拼接/IEEE-754 浮点）、解码、多路实时曲线 |
| **[docs/send_presets.md](docs/send_presets.md)** | GUI 常用报文：保存/快速切换发送配置，新增/编辑、保存/加载、填入主发送 |
| **[docs/test_tzcan_vesc.md](docs/test_tzcan_vesc.md)** | VESC 集成测试脚本详解（`tests/test_tzcan_vesc.py` 用法与协议说明） |
| **[tools/README_CAN_DEBUG_CN.md](tools/README_CAN_DEBUG_CN.md)** | SocketCAN 设备配置与应用集成（DEVICE_CONFIG、设备识别） |

## 安装

```bash
pip install -r requirements.txt          # python-can==4.6.1, numpy, pyside6
```

**Linux/WSL — SocketCAN 接口配置**（使用前需执行一次）：

```bash
# CAN 2.0
sudo ip link set can0 type can bitrate 500000 && sudo ip link set can0 up

# CAN FD
sudo ip link set can0 type can bitrate 500000 dbitrate 2000000 fd on && sudo ip link set can0 up

# 自动发现并配置所有已注册设备（推荐，需先在 DEVICE_CONFIG 中配置）
python3 tools/socketcan_tool.py --discover   # 查看当前设备及路径 hint
python3 tools/socketcan_tool.py --setup      # 按 DEVICE_CONFIG 自动配置所有接口
python3 tools/socketcan_tool.py --shutdown   # 关闭所有接口
```

> `socketcan_tool` 详细文档（DEVICE_CONFIG 配置、设备识别、应用集成）→ **[README_CAN_DEBUG_CN.md](tools/README_CAN_DEBUG_CN.md)**

## 快速开始

### 单通道（最小调用）

```python
from tzcan import CANMessageTransmitter

TX, m_dev, _, _ = CANMessageTransmitter.open("TZUSB2CAN", baud_rate=500000, channels=[0])
tx = TX(m_dev["buses"][0])   # 始终用 m_dev["buses"][ch]，对任意通道号都正确

try:
    tx._send_can_data(0x123, [1, 2, 3, 4])
    ok, data, _ = tx._receive_can_data(target_id=0x123, timeout=0.5, return_msg=True)
finally:
    TX.close_can_device(m_dev)
```

### 多通道（最小调用）

```python
from tzcan import CANMessageTransmitter

TX, m_dev, _, _ = CANMessageTransmitter.open(
    "TZUSB2CAN", baud_rate=500000, channels=[0, 1, 2, 3]
)
txers = {ch: TX(m_dev["buses"][ch]) for ch in [0, 1, 2, 3]}

try:
    txers[0]._send_can_data(0x100, [0xAA])
    txers[2]._send_can_data(0x200, [0xBB])
finally:
    TX.close_can_device(m_dev)   # 一次关闭所有通道
```

> 详细用法（多通道并发收发、CAN FD、VESC 协议、ETHCAN）→ **[docs/usage.md](docs/usage.md)**

## 测试脚本

```bash
# Linux/WSL — 接收
python3 tests/new_test_tzcan_receive.py --mode can --iface can0 --can-br 500k
python3 tests/new_test_tzcan_receive.py --mode fd  --iface can0 --fd-arb 500k --fd-dbr 2m

# Linux/WSL — 发送
python3 tests/new_test_tzcan_send.py --mode can --iface can0 --can-br 500k --freq 1000
python3 tests/new_test_tzcan_send.py --mode fd  --iface can0 --fd-arb 500k --fd-dbr 5m --fd-len 64

# 多通道并发收发
python3 tests/test_tzcan_multichannel.py --channels 0 1 2 3 --tx-channels 0 1 --can-br 500k

# VESC 电机
python3 tests/test_tzcan_vesc.py --iface 0 --can-br 500k --vesc-id 1 --mode receive

# 通信诊断模块演示（moteus）
python3 tools/diagnostics_demo.py --scenario ok --servo-id 1
python3 tools/diagnostics_demo.py --scenario wrong-id --servo-id 30
python3 tools/diagnostics_demo.py --scenario multi-id --servo-ids 31,32,33,34,35,36
python3 tools/diagnostics_demo.py --scenario freq --servo-id 1 --target-hz 200 --duration 5

# Windows — 接收 / 发送（candle/gs_usb）
python tests/test_tzcan_receive_win.py --mode can --backend candle --index 0 --can-br 500k
python tests/test_tzcan_send_win.py    --mode fd  --backend candle --index 0 --fd-arb 500k --fd-dbr 5m
```

> 诊断模块详细说明（快照、三种接入方式、常见 finding、pytest 回归、演示方式）→ **[docs/diagnostics_module.md](docs/diagnostics_module.md)**

## GUI

```bash
python3 gui/main_gui.py          # Linux（若缺少组件：sudo apt-get install libxcb-cursor0）
python  gui/main_gui.py          # Windows
```

功能：设备/速率配置、实时报文收发（单次/周期/突发）、CAN/CAN FD/BRS、总线状态与负载、CSV 导出。

> 信号解析与可视化绘图（按协议解码、多路实时曲线、分段拼接、离线演示）→ **[docs/signal_plot.md](docs/signal_plot.md)**
>
> 常用报文（保存/快速切换发送配置，一键发送、保存/加载）→ **[docs/send_presets.md](docs/send_presets.md)**

## 项目结构

```
.
├── tzcan
│   ├── devices
│   │   ├── base.py         # CANMessageTransmitter 抽象基类 + 注册表（open / choose_can_device）
│   │   ├── tzusb2can.py    # TZUSB2CANTransmitter：python-can 后端（socketcan / candle / gs_usb）
│   │   ├── candle_bus.py   # TZCandleBus：candle_api 0.0.9 的多通道 BusABC 实现（Windows candle 后端）
│   │   └── tzethcan.py     # TZETHCANTransmitter：UDP 配置 + Cannelloni 数据面
│   └── protocols
│       ├── base.py         # CANProtocolBase（别名 TZCanInterface）：send/receive/receiveFD 适配层
│       └── vesc.py         # VESC_CAN：VESC 无刷电机 CAN 协议编解码
├── docs
│   ├── usage.md            # 完整用法指南（单/多通道、FD、VESC、ETHCAN、API 速查）
│   ├── diagnostics_module.md # 通信诊断模块说明（快照、规则、日志、演示脚本、回归测试）
│   └── signal_plot.md      # GUI 信号解析与绘图（可视化协议、解码、多路实时曲线）
├── gui
│   ├── can_communicator.py         # 后台收发/调度器，供 GUI 使用
│   ├── main_gui.py                 # PySide6 上位机
│   └── signal_plot/                # 信号解析与绘图（codec 引擎 + 窗口 + 协议/布局示例）
├── tools
│   ├── diagnostics_demo.py         # 通信诊断模块统一演示脚本（moteus 场景）
│   ├── socketcan_tool.py           # SocketCAN 设备发现与自动配置（DEVICE_CONFIG 为身份映射单一来源）
│   └── README_CAN_DEBUG_CN.md      # SocketCAN 设备配置与应用集成指南（DEVICE_CONFIG 配置、设备识别、应用集成）
├── tests
│   ├── test_tzcan_multichannel.py  # 多通道并发收发测试
│   ├── test_tzcan_vesc.py          # VESC 协议集成测试
└── requirements.txt
```
## ETHCAN（以太网转 CAN）

需先运行 `./setup_cannelloni.sh`。详见 [docs/usage.md § ETHCAN](docs/usage.md#ethcan以太网转-can)。
