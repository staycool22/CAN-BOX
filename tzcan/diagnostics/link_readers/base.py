"""链路状态读取器抽象。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Protocol

from ..models import LinkState


@dataclass
class LinkStats:
    link_state: LinkState = LinkState.UNKNOWN
    tec: Optional[int] = None
    rec: Optional[int] = None
    bus_off_count: Optional[int] = None
    restart_count: Optional[int] = None
    extra: Dict[str, Any] = field(default_factory=dict)


class LinkReader(Protocol):
    def read(self, iface: str) -> LinkStats:
        ...


class NullLinkReader:
    def read(self, iface: str) -> LinkStats:
        del iface
        return LinkStats()
