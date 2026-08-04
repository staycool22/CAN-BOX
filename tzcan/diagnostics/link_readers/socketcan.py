"""SocketCAN 链路状态读取器。"""

from __future__ import annotations

import re
import subprocess

from ..models import LinkState
from .base import LinkStats


_STATE_MAP = {
    "ERROR-ACTIVE": LinkState.ACTIVE,
    "ERROR-WARNING": LinkState.ERROR_WARNING,
    "ERROR-PASSIVE": LinkState.ERROR_PASSIVE,
    "BUS-OFF": LinkState.BUS_OFF,
    "STOPPED": LinkState.NOT_CONNECTED,
}


class SocketCanLinkReader:
    """通过 ip 命令读取 SocketCAN 状态。"""

    def read(self, iface: str) -> LinkStats:
        try:
            result = subprocess.run(
                ["ip", "-details", "-statistics", "link", "show", iface],
                capture_output=True,
                text=True,
                check=False,
            )
        except Exception:
            return LinkStats()

        if result.returncode != 0:
            return LinkStats()

        return self.parse_output(result.stdout)

    @staticmethod
    def parse_output(text: str) -> LinkStats:
        stats = LinkStats()
        if not text:
            return stats

        # 优先解析 can 子系统自身状态，避免误读第一行的 "state UP"。
        state_match = re.search(r"\bcan(?:\s+<[^>]+>)?\s+state\s+([A-Z\-]+)\b", text)
        if not state_match:
            state_match = re.search(r"\bstate\s+([A-Z\-]+)\b", text)
        if state_match:
            stats.link_state = _STATE_MAP.get(state_match.group(1), LinkState.UNKNOWN)

        tec_rec_match = re.search(r"berr-counter\s+tx\s+(\d+)\s+rx\s+(\d+)", text)
        if tec_rec_match:
            stats.tec = int(tec_rec_match.group(1))
            stats.rec = int(tec_rec_match.group(2))

        # 兼容两类计数格式：
        # 1) 单行键值对：re-started 1 ... bus-off 0
        # 2) 表格格式：标题行 + 数值行
        counter_map = SocketCanLinkReader._parse_named_counters(text)
        if "bus-off" in counter_map:
            stats.bus_off_count = counter_map["bus-off"]
        if "re-started" in counter_map:
            stats.restart_count = counter_map["re-started"]

        bitrate_match = re.search(r"\bbitrate\s+(\d+)\b", text)
        if bitrate_match:
            stats.extra["bitrate"] = int(bitrate_match.group(1))

        dbitrate_match = re.search(r"\bdbitrate\s+(\d+)\b", text)
        if dbitrate_match:
            stats.extra["dbitrate"] = int(dbitrate_match.group(1))

        return stats

    @staticmethod
    def _parse_named_counters(text: str) -> dict[str, int]:
        names = ("re-started", "bus-errors", "arbit-lost", "error-warn", "error-pass", "bus-off")
        lines = [line.strip() for line in text.splitlines() if line.strip()]

        # 先尝试逐行内联键值对，避免跨行把表头和下一行数字误匹配到一起。
        for line in lines:
            parsed_inline: dict[str, int] = {}
            for name in names:
                match = re.search(rf"\b{re.escape(name)}\s+(\d+)\b", line)
                if match:
                    parsed_inline[name] = int(match.group(1))
            if parsed_inline:
                return parsed_inline

        # 再尝试标题行 + 数值行
        for idx, line in enumerate(lines[:-1]):
            headers = line.split()
            if "re-started" not in headers or "bus-off" not in headers:
                continue
            values = lines[idx + 1].split()
            if len(values) < len(headers):
                continue
            parsed: dict[str, int] = {}
            for key, value in zip(headers, values):
                if key in names:
                    try:
                        parsed[key] = int(value)
                    except ValueError:
                        pass
            if parsed:
                return parsed
        return {}
