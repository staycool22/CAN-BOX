"""通信诊断中枢。"""

from __future__ import annotations

import math
import time
from collections import defaultdict, deque
from typing import Any, Deque, Dict, Optional

from .link_readers.base import LinkStats, NullLinkReader
from .link_readers.socketcan import SocketCanLinkReader
from .models import ChannelDiag, DiagnosticsSnapshot, IdDiag, LinkState
from .rules import Expectations, evaluate


def _clamp_percent(value: float) -> float:
    return max(0.0, min(100.0, float(value)))


def _safe_float_list_stddev(values: list[float]) -> Optional[float]:
    if len(values) < 2:
        return None
    mean = sum(values) / len(values)
    variance = sum((item - mean) ** 2 for item in values) / len(values)
    return math.sqrt(max(0.0, variance))


def _estimate_frame_time(is_fd: bool, brs: bool, data_len: int, arb_rate: int, data_rate: int) -> float:
    if arb_rate <= 0:
        return 0.0
    if not is_fd:
        return float(45 + max(0, data_len) * 8) / float(arb_rate)
    if brs and data_rate > 0:
        crc_bits = 17 if data_len <= 16 else 21
        data_bits = max(0, data_len) * 8 + crc_bits + 10
        return float(45) / float(arb_rate) + float(data_bits) / float(data_rate)
    return float(45 + max(0, data_len) * 8) / float(arb_rate)


class DiagnosticsHub:
    """聚合多来源统计，按需生成统一诊断快照。"""

    def __init__(
        self,
        backend: str,
        channels: list[int],
        channel_names: Optional[Dict[int, str]] = None,
        iface_map: Optional[Dict[int, str]] = None,
        expected_ids: Optional[Dict[int, list[int]]] = None,
        arb_rate: int = 0,
        data_rate: int = 0,
        link_reader: Optional[Any] = None,
    ):
        self.backend = str(backend or "")
        self.channels = list(channels)
        self.channel_names = dict(channel_names or {})
        self.iface_map = dict(iface_map or {})
        self.expected_ids = dict(expected_ids or {})
        self.arb_rate = int(arb_rate or 0)
        self.data_rate = int(data_rate or 0)
        self.link_reader = link_reader or self._default_link_reader()
        self.start_mono = time.monotonic()
        self.is_connected = bool(self.channels)

        self._tx_times: Dict[int, Deque[float]] = defaultdict(lambda: deque(maxlen=2048))
        self._rx_times: Dict[int, Deque[float]] = defaultdict(lambda: deque(maxlen=2048))
        self._busy_events: Dict[int, Deque[tuple[float, float]]] = defaultdict(lambda: deque(maxlen=4096))
        self._error_frame_count: Dict[int, int] = defaultdict(int)
        self._periodic_targets: Dict[int, float] = {}
        self._per_id_times: Dict[int, Dict[int, Deque[float]]] = defaultdict(lambda: defaultdict(lambda: deque(maxlen=256)))
        self._per_id_meta: Dict[int, Dict[int, dict]] = defaultdict(dict)
        self._link_cache: Dict[int, tuple[float, LinkStats]] = {}
        self._last_gui_stats: Dict[str, Any] = {}

    @classmethod
    def from_mdev(cls, m_dev: dict, open_kwargs: dict) -> "DiagnosticsHub":
        buses = dict(m_dev.get("buses") or {})
        channels = sorted(int(channel) for channel in buses.keys())
        channel_names: Dict[int, str] = {}
        iface_map: Dict[int, str] = {}
        for channel, bus in buses.items():
            channel_int = int(channel)
            bus_channel = getattr(bus, "channel", None)
            if isinstance(bus_channel, str):
                channel_names[channel_int] = bus_channel
                iface_map[channel_int] = bus_channel
            elif bus_channel is not None:
                channel_names[channel_int] = str(bus_channel)
            else:
                channel_names[channel_int] = f"ch{channel_int}"
                if str(m_dev.get("backend", "")) == "socketcan":
                    iface_map[channel_int] = f"can{channel_int}"
        return cls(
            backend=str(m_dev.get("backend") or open_kwargs.get("backend") or ""),
            channels=channels,
            channel_names=channel_names,
            iface_map=iface_map,
            expected_ids=open_kwargs.get("expected_ids"),
            arb_rate=int(open_kwargs.get("baud_rate") or 0),
            data_rate=int(open_kwargs.get("dbit_baud_rate") or 0),
        )

    def _default_link_reader(self) -> Any:
        if self.backend == "socketcan":
            return SocketCanLinkReader()
        return NullLinkReader()

    def _normalize_channel(self, channel: Any) -> Optional[int]:
        if isinstance(channel, int):
            return channel
        if hasattr(channel, "channel"):
            bus_channel = getattr(channel, "channel", None)
            if isinstance(bus_channel, int):
                return bus_channel
            if isinstance(bus_channel, str):
                if bus_channel.startswith("can") and bus_channel[3:].isdigit():
                    return int(bus_channel[3:])
                for ch, name in self.channel_names.items():
                    if name == bus_channel:
                        return ch
        if isinstance(channel, str):
            if channel.startswith("can") and channel[3:].isdigit():
                return int(channel[3:])
            if channel.startswith("TX:"):
                name = channel[3:]
                for ch, ch_name in self.channel_names.items():
                    if ch_name == name:
                        return ch
            if channel.isdigit():
                return int(channel)
        return None

    def _record_busy(self, channel: int, ts: float, duration: float) -> None:
        if duration <= 0:
            return
        self._busy_events[channel].append((ts, duration))

    def _record_per_id(self, channel: int, arbitration_id: int, is_extended: bool, data_len: int, ts: float) -> None:
        times = self._per_id_times[channel][arbitration_id]
        last_seen = times[-1] if times else None
        times.append(ts)
        self._per_id_meta[channel][arbitration_id] = {
            "is_extended": bool(is_extended),
            "dlc_last": int(data_len),
            "last_seen_ts": ts,
            "last_gap_s": (ts - last_seen) if last_seen is not None else None,
        }

    def on_tx(
        self,
        channel: Any,
        arbitration_id: Optional[int] = None,
        data_len: Optional[int] = None,
        is_fd: bool = False,
        brs: bool = False,
        is_extended: bool = False,
        ok: bool = True,
        ts: Optional[float] = None,
    ) -> None:
        if not ok:
            return
        channel_id = self._normalize_channel(channel)
        if channel_id is None:
            return
        stamp = ts if ts is not None else time.monotonic()
        self._tx_times[channel_id].append(stamp)
        if data_len is not None:
            frame_time = _estimate_frame_time(bool(is_fd), bool(brs), int(data_len), self.arb_rate, self.data_rate)
            self._record_busy(channel_id, stamp, frame_time)
        if arbitration_id is not None:
            self._per_id_meta[channel_id].setdefault(int(arbitration_id), {"is_extended": bool(is_extended), "dlc_last": data_len})

    def on_rx_message(self, channel: Any, msg: Any, ok: bool = True, ts: Optional[float] = None) -> None:
        if not ok or msg is None:
            return
        channel_id = self._normalize_channel(channel)
        if channel_id is None:
            channel_id = self._normalize_channel(getattr(msg, "channel", None))
        if channel_id is None:
            return
        stamp = ts if ts is not None else time.monotonic()
        data = getattr(msg, "data", b"")
        data_len = len(data)
        is_fd = bool(getattr(msg, "is_fd", False))
        brs = bool(getattr(msg, "bitrate_switch", False))
        if bool(getattr(msg, "is_error_frame", False)):
            self._error_frame_count[channel_id] += 1
            frame_time = _estimate_frame_time(is_fd, brs, data_len, self.arb_rate, self.data_rate)
            self._record_busy(channel_id, stamp, frame_time)
            return
        self._rx_times[channel_id].append(stamp)
        frame_time = _estimate_frame_time(is_fd, brs, data_len, self.arb_rate, self.data_rate)
        self._record_busy(channel_id, stamp, frame_time)
        arb_id = getattr(msg, "arbitration_id", None)
        if arb_id is not None:
            self._record_per_id(
                channel_id,
                int(arb_id),
                bool(getattr(msg, "is_extended_id", False)),
                data_len,
                stamp,
            )

    def on_rx_result(self, bus_or_channel: Any, recv_result: Any, ts: Optional[float] = None) -> None:
        if not isinstance(recv_result, tuple) or not recv_result:
            return
        ok = bool(recv_result[0])
        if not ok:
            return
        if len(recv_result) >= 3 and recv_result[2] is not None:
            self.on_rx_message(bus_or_channel, recv_result[2], ok=ok, ts=ts)
            return

        channel_id = self._normalize_channel(bus_or_channel)
        if channel_id is None:
            return
        stamp = ts if ts is not None else time.monotonic()
        self._rx_times[channel_id].append(stamp)
        data = recv_result[1] if len(recv_result) > 1 else []
        frame_time = _estimate_frame_time(False, False, len(data), self.arb_rate, self.data_rate)
        self._record_busy(channel_id, stamp, frame_time)

    def note_periodic_target(self, channel: int, target_hz: float) -> None:
        self._periodic_targets[int(channel)] = float(target_hz)

    def ingest_gui_status(self, stats: dict) -> None:
        if isinstance(stats, dict):
            self._last_gui_stats = dict(stats)

    def _recent_values(self, seq: Deque[float], window_s: float = 1.0) -> list[float]:
        now = time.monotonic()
        return [item for item in seq if now - item <= window_s]

    def _build_per_id(self, channel: int) -> Dict[int, IdDiag]:
        result: Dict[int, IdDiag] = {}
        now = time.monotonic()
        for arbitration_id, seq in self._per_id_times[channel].items():
            times = list(seq)
            meta = self._per_id_meta[channel].get(arbitration_id, {})
            recent = [item for item in times if now - item <= 1.0]
            gaps = [later - earlier for earlier, later in zip(times[:-1], times[1:])]
            result[arbitration_id] = IdDiag(
                arbitration_id=arbitration_id,
                is_extended=bool(meta.get("is_extended", False)),
                rx_count=len(times),
                rx_fps=float(len(recent)),
                last_seen_ts=meta.get("last_seen_ts"),
                last_gap_s=meta.get("last_gap_s"),
                mean_period_ms=(sum(gaps) / len(gaps) * 1000.0) if gaps else None,
                jitter_ms=(_safe_float_list_stddev(gaps) * 1000.0) if len(gaps) >= 2 else None,
                dlc_last=meta.get("dlc_last"),
            )
        return result

    def _read_link_stats(self, channel: int) -> LinkStats:
        iface = self.iface_map.get(channel) or self.channel_names.get(channel, "")
        now = time.monotonic()
        cached = self._link_cache.get(channel)
        if cached and now - cached[0] < 1.0:
            return cached[1]
        try:
            stats = self.link_reader.read(iface) if iface else LinkStats()
        except Exception:
            stats = LinkStats()
        self._link_cache[channel] = (now, stats)
        return stats

    def _channel_diag(self, channel: int) -> ChannelDiag:
        link_stats = self._read_link_stats(channel)
        tx_times = list(self._tx_times[channel])
        rx_times = list(self._rx_times[channel])
        tx_recent = self._recent_values(self._tx_times[channel])
        rx_recent = self._recent_values(self._rx_times[channel])
        tx_gaps = [later - earlier for earlier, later in zip(tx_times[:-1], tx_times[1:])]

        busy_sum = sum(duration for ts, duration in self._busy_events[channel] if time.monotonic() - ts <= 1.0)
        per_id = self._build_per_id(channel)

        diag = ChannelDiag(
            channel=channel,
            name=self.channel_names.get(channel, f"ch{channel}"),
            is_connected=self.is_connected and channel in self.channels,
            link_state=link_stats.link_state or LinkState.UNKNOWN,
            rx_count=len(rx_times),
            tx_count=len(tx_times),
            rx_fps=float(len(rx_recent)),
            tx_fps=float(len(tx_recent)),
            bus_load_pct=_clamp_percent(busy_sum * 100.0),
            error_frame_count=self._error_frame_count[channel],
            tec=link_stats.tec,
            rec=link_stats.rec,
            bus_off_count=link_stats.bus_off_count,
            restart_count=link_stats.restart_count,
            tx_target_hz=self._periodic_targets.get(channel),
            tx_achieved_hz=float(len(tx_recent)) if tx_recent else None,
            tx_jitter_ms=(_safe_float_list_stddev(tx_gaps) * 1000.0) if len(tx_gaps) >= 2 else None,
            per_id=per_id,
        )

        gui_channels = self._last_gui_stats.get("channels", {}) if isinstance(self._last_gui_stats, dict) else {}
        gui_channel = gui_channels.get(channel)
        if isinstance(gui_channel, dict):
            diag.rx_fps = float(gui_channel.get("rx_fps", diag.rx_fps))
            diag.tx_fps = float(gui_channel.get("tx_fps", diag.tx_fps))
            diag.bus_load_pct = _clamp_percent(gui_channel.get("bus_load", diag.bus_load_pct))
            if diag.tx_target_hz is not None:
                diag.tx_achieved_hz = diag.tx_fps
        return diag

    def snapshot(self) -> DiagnosticsSnapshot:
        channels = {channel: self._channel_diag(channel) for channel in self.channels}
        snapshot = DiagnosticsSnapshot(
            ts_wall=time.time(),
            ts_mono=time.monotonic(),
            backend=self.backend,
            is_connected=self.is_connected,
            channels=channels,
            findings=[],
        )
        snapshot.findings = evaluate(snapshot, Expectations(expected_ids=self.expected_ids))
        return snapshot
