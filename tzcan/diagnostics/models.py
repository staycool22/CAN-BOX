"""通信诊断数据模型。"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field, is_dataclass
from enum import Enum
from typing import Any, Dict, Optional


class LinkState(str, Enum):
    UNKNOWN = "unknown"
    ACTIVE = "error_active"
    ERROR_WARNING = "error_warning"
    ERROR_PASSIVE = "error_passive"
    BUS_OFF = "bus_off"
    NOT_CONNECTED = "not_connected"


class Severity(str, Enum):
    OK = "ok"
    INFO = "info"
    WARN = "warn"
    ERROR = "error"


@dataclass
class IdDiag:
    arbitration_id: int
    is_extended: bool = False
    rx_count: int = 0
    rx_fps: float = 0.0
    last_seen_ts: Optional[float] = None
    last_gap_s: Optional[float] = None
    mean_period_ms: Optional[float] = None
    jitter_ms: Optional[float] = None
    dlc_last: Optional[int] = None


@dataclass
class ChannelDiag:
    channel: int
    name: str = ""
    is_connected: bool = False
    link_state: LinkState = LinkState.UNKNOWN
    rx_count: int = 0
    tx_count: int = 0
    rx_fps: float = 0.0
    tx_fps: float = 0.0
    bus_load_pct: float = 0.0
    error_frame_count: int = 0
    tec: Optional[int] = None
    rec: Optional[int] = None
    bus_off_count: Optional[int] = None
    restart_count: Optional[int] = None
    tx_target_hz: Optional[float] = None
    tx_achieved_hz: Optional[float] = None
    tx_jitter_ms: Optional[float] = None
    per_id: Dict[int, IdDiag] = field(default_factory=dict)


@dataclass
class DiagnosticFinding:
    severity: Severity
    code: str
    channel: Optional[int]
    message: str
    hint: str


def _convert(obj: Any) -> Any:
    if isinstance(obj, Enum):
        return obj.value
    if is_dataclass(obj):
        return {key: _convert(value) for key, value in asdict(obj).items()}
    if isinstance(obj, dict):
        return {key: _convert(value) for key, value in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_convert(item) for item in obj]
    return obj


@dataclass
class DiagnosticsSnapshot:
    ts_wall: float
    ts_mono: float
    backend: str
    is_connected: bool
    channels: Dict[int, ChannelDiag] = field(default_factory=dict)
    findings: list[DiagnosticFinding] = field(default_factory=list)

    def to_dict(self) -> dict:
        return _convert(self)

    def summary_text(self) -> str:
        if not self.channels:
            return "通信诊断：未发现通道信息"

        errors = [item for item in self.findings if item.severity == Severity.ERROR]
        warns = [item for item in self.findings if item.severity == Severity.WARN]
        if errors:
            return f"通信诊断：存在 {len(errors)} 个错误，首个问题：{errors[0].message}"
        if warns:
            return f"通信诊断：存在 {len(warns)} 个告警，首个告警：{warns[0].message}"

        active_channels = sum(1 for item in self.channels.values() if item.is_connected)
        return f"通信诊断：{active_channels} 个通道在线，未发现明显异常"

    def has_error(self) -> bool:
        return any(item.severity == Severity.ERROR for item in self.findings)
