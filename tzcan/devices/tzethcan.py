import os
import socket
import struct
import sys
import time
import can
from typing import Dict, List, Optional, Tuple

from .base import CANMessageTransmitter

# ethcan_tool 在 tools/eth 下（无 __init__.py 的目录），按路径导入；
# 与 tz_controller 对 socketcan_tool 的导入方式一致。
_ETHCAN_TOOLS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "tools", "eth")
)
if _ETHCAN_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _ETHCAN_TOOLS_DIR)
import ethcan_tool

# Cannelloni Protocol Constants for Config
class ETHCANConstants:
    CANNELLONI_VERSION = 2
    CANNELLONI_OP_CONFIG = 1
    TARGET_IP = "192.168.100.11"
    TARGET_PORT_BASE = 20000
    PROTOCOL = "UDP" # Options: "UDP", "TCP"
    # cannelloni 桥接日志目录（与 setup_cannelloni*.sh 的 LOG_DIR 一致）
    BRIDGE_LOG_DIR = ethcan_tool.DEFAULT_LOG_DIR
    # 置 "0"/"false" 可关闭自动搭桥（改由 systemd 等外部方式管理 cannelloni 时用）
    AUTO_SETUP_ENV = "ETHCAN_AUTO_SETUP"

@CANMessageTransmitter.register("TZETHCAN")
class TZETHCANTransmitter(CANMessageTransmitter):
    """
    Hybrid Implementation:
    1. Control Plane: Sends raw UDP/TCP OpCode 1 packets to HPM for baud rate config.
    2. Data Plane: Uses standard python-can (SocketCAN) via vcan interfaces bridged by cannelloni.
    """

    def __init__(self, channel_handle: can.BusABC, channel_id: int = 0, is_canfd: bool = False):
        super().__init__(channel_handle)
        self.bus = channel_handle
        self.channel_id = channel_id
        self.is_canfd = is_canfd

    def _send_can_data(self, send_id, data_list, is_ext_frame=False, is_fd=False, brs=0, esi=0):
        # Delegate to python-can (same as TZUSB2CANTransmitter)
        try:
            # Enforce CAN 2.0 mode if configured as such
            if not self.is_canfd:
                is_fd = False
                brs = 0

            msg = can.Message(
                arbitration_id=send_id,
                data=bytes(bytearray(data_list)),
                is_extended_id=bool(is_ext_frame),
                is_fd=bool(is_fd),
                bitrate_switch=bool(brs),
                error_state_indicator=bool(esi),
                check=True
            )
            self.bus.send(msg)
            return True
        except can.CanError as e:
            print(f"Tx Error: {e}")
            return False
        except ValueError as e:
            print(f"Value Error: {e}")
            return False

    def _receive_can_data(self, target_id=None, timeout=5, is_ext_frame=None, is_fd=False, return_msg=False):
        # Delegate to python-can
        try:
            msg = self.bus.recv(timeout=timeout)
            if msg:
                result = (
                    msg.arbitration_id,
                    list(msg.data),
                    msg.is_extended_id,
                    msg.is_fd,
                    msg.bitrate_switch,
                    msg.error_state_indicator
                )
                if return_msg:
                    return result + (msg,)
                return result
            return None
        except can.CanError:
            return None

    @staticmethod
    def _send_config(ch_index, baud_rate, dbit_baud_rate, target_ip=None, target_port=None):
        """Sends the custom Cannelloni Config packet to HPM board via UDP or TCP"""
        ip = target_ip if target_ip is not None else ETHCANConstants.TARGET_IP
        try:
            payload = bytearray()
            payload.extend(struct.pack('!BBBH', ETHCANConstants.CANNELLONI_VERSION, ETHCANConstants.CANNELLONI_OP_CONFIG, 0, 0))
            payload.extend(struct.pack('!II', int(baud_rate), int(dbit_baud_rate)))
            resolved_target_port = (
                int(target_port)
                if target_port is not None
                else ETHCANConstants.TARGET_PORT_BASE + int(ch_index)
            )

            if ETHCANConstants.PROTOCOL == "UDP":
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.settimeout(1.0)
                sock.sendto(payload, (ip, resolved_target_port))
                sock.close()
                print(f"Sent UDP BaudConfig to {ip}:{resolved_target_port} (Nom={baud_rate}, Data={dbit_baud_rate})")

            elif ETHCANConstants.PROTOCOL == "TCP":
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(1.0)
                try:
                    sock.connect((ip, resolved_target_port))
                    sock.sendall(payload)
                    print(f"Sent TCP BaudConfig to {ip}:{resolved_target_port} (Nom={baud_rate}, Data={dbit_baud_rate})")
                finally:
                    sock.close()

            else:
                print(f"Unknown Protocol: {ETHCANConstants.PROTOCOL}")

        except Exception as e:
            print(f"Failed to send baud config ({ETHCANConstants.PROTOCOL}): {e}")

    @staticmethod
    def _resolve_channel_network(
        ch_index: int,
        channel_configs: Optional[Dict[int, Dict[str, object]]] = None,
        target_map: Optional[Dict[int, Dict[str, object]]] = None,
        target_ip: Optional[str] = None,
    ) -> Tuple[str, int]:
        cfg = {}
        if channel_configs:
            cfg = channel_configs.get(ch_index) or channel_configs.get(str(ch_index)) or {}
        if not cfg and target_map:
            cfg = target_map.get(ch_index) or target_map.get(str(ch_index)) or {}

        resolved_ip = cfg.get("target_ip") or target_ip or ETHCANConstants.TARGET_IP
        resolved_port = cfg.get("target_port")
        if resolved_port is None:
            resolved_port = cfg.get("udp_config_port")
        if resolved_port is None:
            # 与桥接侧同一条约定：每板 4 通道，板上通道号 = channel % 4
            resolved_port = ethcan_tool.default_remote_port(int(ch_index))
        return str(resolved_ip), int(resolved_port)

    @staticmethod
    def _channel_cfg(
        ch_index: int,
        channel_configs: Optional[Dict[int, Dict[str, object]]] = None,
        target_map: Optional[Dict[int, Dict[str, object]]] = None,
    ) -> Dict[str, object]:
        """单通道的 yaml 配置（兼容 int / str 键），无配置返回空 dict。"""
        for cfgs in (channel_configs, target_map):
            if not cfgs:
                continue
            cfg = cfgs.get(ch_index) or cfgs.get(str(ch_index)) or {}
            if cfg:
                return cfg
        return {}

    @staticmethod
    def _resolve_bridge_networks(
        channels: List[int],
        target_ip: Optional[str],
        channel_configs: Optional[Dict[int, Dict[str, object]]] = None,
        target_map: Optional[Dict[int, Dict[str, object]]] = None,
    ) -> Dict[int, Dict[str, object]]:
        """整理每个通道的 cannelloni 桥接参数（remote_ip / remote_port / local_port）。

        remote_port = 通道的 HPM 数据端口（= 波特率配置包端口，yaml `target_port`
        或 20000+板上通道号）；local_port 按本地约定自动分配，接口配置里的
        `local_port` 可显式覆盖（多块板端口冲突时用）。
        """
        networks: Dict[int, Dict[str, object]] = {}
        for ch in channels:
            cfg = TZETHCANTransmitter._channel_cfg(ch, channel_configs, target_map)
            remote_ip = cfg.get("target_ip") or target_ip or ETHCANConstants.TARGET_IP
            remote_port = cfg.get("target_port")
            if remote_port is None:
                remote_port = cfg.get("udp_config_port")
            if remote_port is None:
                remote_port = ethcan_tool.default_remote_port(ch)
            local_port = cfg.get("local_port")
            if local_port is None:
                local_port = ethcan_tool.default_local_port(ch)
            networks[int(ch)] = {
                "remote_ip": str(remote_ip),
                "remote_port": int(remote_port),
                "local_port": int(local_port),
            }
        return networks

    @classmethod
    def _ensure_bridge_ready(
        cls,
        networks: Dict[int, Dict[str, object]],
    ) -> None:
        """幂等调用 ethcan_tool 搭桥（vcan UP + cannelloni 运行）。

        ETHCAN_AUTO_SETUP=0/false 可关闭自动搭桥（由外部管理 cannelloni 时用）。
        搭桥失败不静默：vcan 打不开本来就会失败，这里提前给出明确原因。
        """
        if os.environ.get(ETHCANConstants.AUTO_SETUP_ENV, "1").strip().lower() in ("0", "false"):
            return
        try:
            ethcan_tool.ensure_ethcan_ready(
                networks,
                log_dir=ETHCANConstants.BRIDGE_LOG_DIR,
            )
        except ethcan_tool.LinkCheckError as exc:
            raise ImportError(f"ETHCAN 自动搭桥失败: {exc}") from exc

    @staticmethod
    def init_can_device(baud_rate=500000, dbit_baud_rate=2000000, channels=None,
                        fd=False, can_type=0, canfd_standard=0, channel_count=None,
                        target_ip=None, channel_configs=None, target_map=None,
                        auto_setup=True):
        """
        0. (auto_setup) 幂等调用 ethcan_tool 搭桥: 创建/拉起 vcan, 启动 cannelloni
           (等效于手工执行 setup_cannelloni*.sh; 已就绪的通道直接跳过).
        1. Sends Config packets to HPM board (Protocol defined in ETHCANConstants).
        2. Initializes python-can SocketCAN interfaces (vcan0, vcan1...)

        Args:
            fd: True for CAN-FD, False for CAN 2.0 (can_type=1 also accepted for compat)
            auto_setup: 打开前自动执行 ethcan_tool 搭桥; 置 False 恢复旧行为
                (要求手工先跑 setup_cannelloni*.sh), 也可用环境变量
                ETHCAN_AUTO_SETUP=0 全局关闭。
        """
        if channels is None:
            channels = [0]

        buses = {}
        is_canfd = fd or (can_type == 1)

        if not is_canfd:
            dbit_baud_rate = baud_rate

        # 阶段 0：自动搭桥（vcan UP + cannelloni），替代手工 setup_cannelloni*.sh。
        # 依赖请求通道的逐通道网络参数；等价于 USBCAN 那条路里 socketcan_tool 的
        # "按配置自动 ip link"步骤。
        if auto_setup:
            networks = TZETHCANTransmitter._resolve_bridge_networks(
                [int(ch) for ch in channels],
                target_ip,
                channel_configs=channel_configs,
                target_map=target_map,
            )
            TZETHCANTransmitter._ensure_bridge_ready(networks)

        # 阶段 1：向所有通道发送波特率配置包
        for ch in channels:
            channel_ip, channel_port = TZETHCANTransmitter._resolve_channel_network(
                int(ch),
                channel_configs=channel_configs,
                target_map=target_map,
                target_ip=target_ip,
            )
            TZETHCANTransmitter._send_config(
                ch,
                baud_rate,
                dbit_baud_rate,
                target_ip=channel_ip,
                target_port=channel_port,
            )

        # 等待 HPM 完成波特率切换，再打开 vcan 接口
        if channels:
            time.sleep(0.1)

        # 阶段 2：打开对应 vcan 接口
        for ch in channels:
            interface_name = f"vcan{ch}"
            try:
                bus = can.Bus(interface='socketcan', channel=interface_name, fd=True)
                buses[ch] = bus  # 存原始 can.Bus，供 TX(m_dev["buses"][ch]) 使用
            except Exception as e:
                print(f"Failed to open {interface_name}: {e}")
                raise ImportError(
                    f"Could not open {interface_name}: {e}. "
                    f"ETHCAN 需要该 vcan 接口且 cannelloni 桥接在跑"
                    f"(自动搭桥已尝试; 手动恢复: python drivers/can-box/tools/eth/"
                    f"ethcan_tool.py --ensure --channels {ch} "
                    f"--remote-ip <板卡IP>, 或检查 cannelloni 是否已安装)。"
                )

        m_dev = {
            "backend": "tzethcan",
            "buses": buses,
            "config": {
                "baud_rate": baud_rate,
                "dbit_baud_rate": dbit_baud_rate,
                "channels": channels,
                "fd": is_canfd,
                "channel_configs": channel_configs or target_map or {},
            },
        }
        ch0 = buses.get(channels[0]) if channels else None
        ch1 = buses.get(channels[1]) if len(channels) > 1 else None
        return m_dev, ch0, ch1

    @staticmethod
    def close_can_device(m_dev, channel_handle0=None, channel_handle1=None):
        if isinstance(m_dev, dict) and "buses" in m_dev:
            seen = set()
            for bus in m_dev["buses"].values():
                if id(bus) not in seen:
                    seen.add(id(bus))
                    try:
                        bus.shutdown()
                    except Exception:
                        pass
        else:
            for handle in (channel_handle0, channel_handle1):
                if handle is not None:
                    try:
                        handle.shutdown()
                    except Exception:
                        pass
