"""moteus CAN-FD 协议适配层（TZCAN）。

**协议本身不再在本仓库里实现一遍。** 寄存器表、multiplex 编解码、量纲缩放、
指令拼装全部直接复用上游 `moteus` python 库（`moteus.protocol` / `moteus.multiplex`
/ `moteus.moteus`）；本模块只负责三件 TZCAN 特有的事：

1. 把库产出的 `moteus.Command` 转成 TZCAN 需要的 (arbitration_id, payload, fd/brs)，
   并经 `CANProtocolBase` 发到 tzcan 收发器上；
2. 把库返回的 CAN 帧解成 `MoteusResult`，用 `Register` 键给出物理量；
3. 保留 socketcan 的接口配置（bitrate / dbitrate / sample-point / fd）——**复用**
   库里的 `moteus.pythoncan_device._maybe_start_socketcan`，而不是在这里另抄一份
   `ip link` 逻辑（那正是当初驱动起来最脆的一段）。

需要 `moteus` 包可用：`pip install moteus`（或把
`~/tz_box/moteus-python-packages/moteus` 加进 PYTHONPATH）。
"""

from __future__ import annotations

import copy
import io
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple, Union

try:
    from moteus import multiplex as mp
    from moteus.moteus import (
        CommandError,
        Controller as _LibraryController,
        CurrentResolution as _LibraryCurrentResolution,
        PwmResolution as _LibraryPwmResolution,
        PositionResolution as _LibraryPositionResolution,
        QueryResolution as _LibraryQueryResolution,
    )
    from moteus.protocol import (
        Mode,
        Register,
        Writer,
        parse_registers,
        parse_reply,
        scale_register,
    )
except ImportError as exc:  # pragma: no cover - 依赖缺失时给出可操作的提示
    raise ImportError(
        "tzcan.protocols.moteus 现在直接依赖上游 `moteus` python 库（协议不再本地实现）。"
        "请先安装: pip install moteus  "
        "或把 moteus 源码目录（例如 ~/tz_box/moteus-python-packages/moteus）加入 PYTHONPATH。"
    ) from exc

from .base import CANProtocolBase


# ---- multiplex 分辨率常量（直接取自库，避免本地再抄一份）--------------------
INT8 = mp.INT8
INT16 = mp.INT16
INT32 = mp.INT32
F32 = mp.F32
IGNORE = mp.IGNORE

WRITE_INT8 = mp.WRITE_INT8
WRITE_INT16 = mp.WRITE_INT16
WRITE_INT32 = mp.WRITE_INT32
WRITE_F32 = mp.WRITE_F32
READ_BASE = mp.READ_BASE
REPLY_BASE = mp.REPLY_BASE
WRITE_ERROR = mp.WRITE_ERROR
READ_ERROR = mp.READ_ERROR
STREAM_CLIENT_DATA = mp.STREAM_CLIENT_DATA
STREAM_SERVER_DATA = mp.STREAM_SERVER_DATA
STREAM_CLIENT_POLL = mp.STREAM_CLIENT_POLL
NOP = mp.NOP

SubframeType = mp.SubframeType
RegisterSubframe = mp.RegisterSubframe
ErrorSubframe = mp.ErrorSubframe
StreamSubframe = mp.StreamSubframe
WriteCombiner = mp.WriteCombiner
parse_frame = mp.parse_frame

saturate = mp.saturate
read_varuint = mp.read_varuint
resolution_size = mp.resolution_size


# ---- resolution：直接继承库的类，只补回"能用关键字构造"这件事 ----------------
def _resolution_fields(base: type) -> tuple:
    """列出库里某个 resolution 类的字段名。

    库的 resolution 是"类属性模板"（没有 `__init__`），字段就是类里那些整数常量；
    这里直接扫 `__dict__`，将来库加字段我们自动跟上，不用手抄一张表。
    """
    names = [k for k, v in vars(base).items() if not k.startswith("__") and isinstance(v, int)]
    if "_extra" in vars(base):
        names.append("_extra")
    return tuple(names)


class _ResolutionKwargsMixin:
    """让库的 resolution 类可以按关键字构造，并把值固化到**实例**上。

    库里这些是类属性：`QueryResolution(...)` 本来会直接 TypeError，而调用方
    （`hardware/adapters/moteus.py` 及其下游配置）一直在用关键字构造。
    顺带把字段抄进实例，语义更安全 —— 改一台电机的 resolution 不会再顺着类属性
    漏到别的电机上。
    """

    def __init__(self, **kwargs):
        super().__init__()
        # mro 里第一个真正带 resolution 字段的类就是库那个基类
        # （紧跟在本 mixin 后面的是 mixin 自己，没有字段）。
        fields = ()
        for klass in type(self).__mro__:
            if klass in (_ResolutionKwargsMixin, object):
                continue
            fields = _resolution_fields(klass)
            if fields:
                break
        for name in fields:
            setattr(self, name, getattr(type(self), name, getattr(self, name, None)))
        if "_extra" in fields:
            self._extra = dict(getattr(self, "_extra", None) or {})
        unknown = set(kwargs) - set(fields)
        if unknown:
            raise TypeError(f"{type(self).__name__} 没有这些字段: {sorted(unknown)}")
        for name, value in kwargs.items():
            setattr(self, name, dict(value) if isinstance(value, dict) else value)


class QueryResolution(_ResolutionKwargsMixin, _LibraryQueryResolution):
    """查询哪些寄存器、用什么分辨率（`_extra` 里可枚举任意额外寄存器）。"""


class PositionResolution(_ResolutionKwargsMixin, _LibraryPositionResolution):
    """position 模式各寄存器的分辨率。"""


class CurrentResolution(_ResolutionKwargsMixin, _LibraryCurrentResolution):
    """current 模式（`d_A` / `q_A`）的分辨率。"""


class PwmResolution(_ResolutionKwargsMixin, _LibraryPwmResolution):
    """aux PWM 各通道的分辨率（本模块默认统一用 F32，见 `_default_pwm_resolution`）。"""


#: aux 端口 → (首个/末个 PWM 输出寄存器)。moteus 的 aux1、aux2 各带 5 路 PWM,
#: 寄存器是连续的: aux1 = 0x076..0x07A, aux2 = 0x07B..0x07F。
AUX_PWM_REGISTER_RANGE: Dict[int, Tuple[int, int]] = {
    1: (int(Register.AUX1_PWM1), int(Register.AUX1_PWM5)),
    2: (int(Register.AUX2_PWM1), int(Register.AUX2_PWM5)),
}

#: 控制台 `auxN pwm <ch> <duty>` 用的关键字前缀 → 通道号。
_AUX_PWM_KWARG_PREFIX = {1: "aux1_pwm", 2: "aux2_pwm"}


def aux_pwm_register(aux: int, channel: int) -> int:
    """控制台 `aux2 pwm 3 0.5` 里的 (aux=2, channel=3) → 寄存器 0x07D。

    用途是**回读**当前占空比（`QueryResolution._extra` 里枚举它，值就是 0~1）。
    实测往这个寄存器写值是**写不动引脚**的 —— 它只是个镜像，真正驱动引脚的是控制台
    命令 `auxN pwm <ch> <duty>`（`hardware/adapters/moteus.py` 的 `MoteusConsole`）。要控抱闸/电磁阀就走
    控制台通道，`make_aux_pwm` 只是那条命令的协议形式，写了也不保证机构动作。

    ⚠️ PWM **周期**不在这里 —— 那是固件项 `conf set auxN.pwm_period_us`, 要在控制台
    每台电机设一次并 `conf save`。周期没设过也能写占空比、不报错, 但输出方波是固件
    默认周期, 抱闸的吸合力度就不对 —— 是那种"指令全成功但机构不动作"的静默故障。
    """
    if int(aux) not in AUX_PWM_REGISTER_RANGE:
        raise ValueError(f"moteus 只有 aux1 / aux2 两路, 得到 aux={aux!r}")
    lo, _ = AUX_PWM_REGISTER_RANGE[int(aux)]
    if not 1 <= int(channel) <= 5:
        raise ValueError(f"每路 aux 只有 5 个 PWM 通道, 得到 channel={channel!r}")
    return lo + int(channel) - 1


@dataclass
class MoteusCommand:
    arbitration_id: int
    data: bytes
    is_extended_id: bool
    is_fd: bool = True
    bitrate_switch: bool = True


@dataclass
class MoteusResult:
    id: int
    arbitration_id: int
    values: Dict[int, Any]
    data: bytes


def make_arbitration_id(destination: int, source: int = 0, reply_required: bool = False, can_prefix: int = 0) -> int:
    """destination | source<<8 | can_prefix<<16 | (reply_required << 15)。

    上游库把这段写在 `moteus.transport.Transport.cycle()` 里且没有导出成函数,
    所以这里保留一份 TZCAN 侧的等价实现 —— 是拼 CAN ID, 不是协议逻辑。
    """
    return (
        (int(destination) & 0x7F)
        | (0x8000 if reply_required else 0)
        | ((int(source) & 0x7F) << 8)
        | ((int(can_prefix) & 0x1FFF) << 16)
    )


def parse_message(message_or_arbitration_id: Any, data: Optional[bytes] = None) -> MoteusResult:
    """解一帧回复。寄存器值由库的 `parse_reply` 缩放好, 键是 `Register`(int)。"""
    if data is None and hasattr(message_or_arbitration_id, "arbitration_id"):
        arbitration_id = int(message_or_arbitration_id.arbitration_id)
        payload = bytes(message_or_arbitration_id.data)
    else:
        arbitration_id = int(message_or_arbitration_id)
        payload = bytes(data or b"")
    return MoteusResult(
        id=(arbitration_id >> 8) & 0x7F,
        arbitration_id=arbitration_id,
        values=parse_reply(payload),
        data=payload,
    )


def parse_diagnostic_data(data: bytes, channel: int = 1) -> bytes:
    """从一帧回复里取出诊断通道的字节流（`tel stop` / `conf get` 走的就是它）。"""
    response = bytearray()
    for subframe in parse_frame(data):
        if isinstance(subframe, StreamSubframe):
            if subframe.type == SubframeType.STREAM_SERVER_TO_CLIENT and subframe.channel == channel:
                response.extend(subframe.data)
    return bytes(response)


def _materialize_resolution(template: Any) -> Any:
    """把 resolution 模板固化成一份**每控制器独立**的实例。

    库那边 `_extra` 可能是共享的 dict；复制实例 + 复制 `_extra`，保住本模块原先
    "每台电机一份配置"的语义。
    """
    clone = copy.copy(template)
    if hasattr(clone, "_extra"):
        clone._extra = dict(getattr(clone, "_extra", None) or {})
    return clone


def _default_pwm_resolution() -> PwmResolution:
    """PWM 一律用 F32 发(旧实现就是 F32), 库默认是 INT16。"""
    pr = PwmResolution()
    for name in [
        "aux1_pwm1", "aux1_pwm2", "aux1_pwm3", "aux1_pwm4", "aux1_pwm5",
        "aux2_pwm1", "aux2_pwm2", "aux2_pwm3", "aux2_pwm4", "aux2_pwm5",
    ]:
        setattr(pr, name, F32)
    return pr


def configure_socketcan(
    interface: str,
    *,
    bitrate: int = 1_000_000,
    data_bitrate: int = 5_000_000,
    fd: bool = True,
    sample_point: Optional[float] = None,
    data_sample_point: Optional[float] = None,
) -> None:
    """按 moteus 的口径配置/拉起一个 socketcan 接口。

    直接调用库里的 `moteus.pythoncan_device._maybe_start_socketcan`（down →
    type/bitrate[/dbitrate]/sample-point → up，权限不足时只 warning 不抛），
    **不在本仓库另抄一份 `ip link` 逻辑** —— 两份配置一旦漂移，出现"库能跑、
    驱动跑不起来"这种最难查的问题。

    `sample_point` / `data_sample_point` 传 0~1 的比例（或 >1 的百分数）。
    """
    from moteus.pythoncan_device import _maybe_start_socketcan

    _maybe_start_socketcan(
        str(interface),
        {
            "bitrate": int(bitrate),
            "data_bitrate": int(data_bitrate),
            "fd": bool(fd),
            "sample_point": sample_point,
            "data_sample_point": data_sample_point,
        },
    )


class MoteusController(CANProtocolBase):
    """一台 moteus 伺服。指令拼装委托给上游 `moteus.Controller`。

    Args:
        transmitter: 已初始化的 TZCAN 收发器（`CANProtocolBase.send` 走它）。
        servo_id: 电机 CAN id。
        source_id: 主机 CAN id（默认 0）。
        can_prefix: 13 位前缀，用于多条总线区分。
        bitrate_switch: 是否发 CAN-FD 的 BRS 位（moteus 走 FD 高速段）。
    """

    def __init__(
        self,
        transmitter: Any,
        servo_id: int = 1,
        source_id: int = 0,
        can_prefix: int = 0,
        bitrate_switch: bool = True,
        query_resolution: Optional[QueryResolution] = None,
        position_resolution: Optional[PositionResolution] = None,
        current_resolution: Optional[CurrentResolution] = None,
        pwm_resolution: Optional[PwmResolution] = None,
    ):
        super().__init__(transmitter)
        self.servo_id = int(servo_id)
        self.source_id = int(source_id)
        self.can_prefix = int(can_prefix)
        self.bitrate_switch = bool(bitrate_switch)

        self.query_resolution = _materialize_resolution(query_resolution or QueryResolution())
        self.position_resolution = _materialize_resolution(position_resolution or PositionResolution())
        self.current_resolution = _materialize_resolution(current_resolution or CurrentResolution())
        self.pwm_resolution = _materialize_resolution(pwm_resolution or _default_pwm_resolution())

        self._moteus = _LibraryController(
            id=self.servo_id,
            source_can_id=self.source_id,
            can_prefix=self.can_prefix,
            query_resolution=self.query_resolution,
            position_resolution=self.position_resolution,
            current_resolution=self.current_resolution,
            pwm_resolution=self.pwm_resolution,
        )
        self.max_diagnostic_write = 61

    # -- 指令构造 -------------------------------------------------------------
    @property
    def query_data(self) -> bytes:
        """当前默认 query 的 payload（已按 resolution 合并好）。"""
        return self._moteus._query_data

    @property
    def expected_reply_size(self) -> int:
        return int(self._moteus._default_query_reply_size)

    def _make_command(self, payload: bytes, reply_required: bool = False) -> MoteusCommand:
        """裸 payload → CAN 帧。

        库里能拼的都是寄存器指令；console 这种**自己造 subframe** 的通道
        （`hardware/adapters/moteus.py` 的 `MoteusConsole`，stream poll/write）走这里。
        """
        arbitration_id = make_arbitration_id(
            self.servo_id,
            source=self.source_id,
            reply_required=reply_required,
            can_prefix=self.can_prefix,
        )
        return MoteusCommand(
            arbitration_id=arbitration_id,
            data=bytes(payload),
            is_extended_id=arbitration_id > 0x7FF,
            is_fd=True,
            bitrate_switch=self.bitrate_switch,
        )

    def _to_command(self, command: Any) -> MoteusCommand:
        return self._make_command(
            command.data,
            reply_required=bool(command.reply_required),
        )

    def make_query(self, query_override: Optional[QueryResolution] = None) -> MoteusCommand:
        return self._to_command(self._moteus.make_query(query_override))

    def make_stop(self, query: bool = False, query_override: Optional[QueryResolution] = None) -> MoteusCommand:
        return self._to_command(self._moteus.make_stop(query=query, query_override=query_override))

    def make_position(self, **kwargs: Any) -> MoteusCommand:
        """position 模式。kwargs 直接透传给库的 `make_position`
        （position/velocity/feedforward_torque/kp_scale/maximum_torque/
        watchdog_timeout/velocity_limit/accel_limit/kiv_scale/query/query_override...）。
        """
        return self._to_command(self._moteus.make_position(**kwargs))

    def make_current(
        self,
        *,
        d_A: Optional[float] = None,
        q_A: Optional[float] = None,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
    ) -> MoteusCommand:
        """current 模式。

        d_A / q_A **必须成对给**。库那边 `WriteCombiner` 的分辨率列表和实际写入顺序
        是错开一位的（上游自带的问题），只给一个会在库里深一层抛 `TypeError:
        must be real number, not NoneType`。这里提前拦下来，给一句能看懂的话。
        """
        if (d_A is None) != (q_A is None):
            raise ValueError(f"make_current 需要同时给 d_A 和 q_A，得到 d_A={d_A!r}, q_A={q_A!r}")
        return self._to_command(
            self._moteus.make_current(d_A=d_A, q_A=q_A, query=query, query_override=query_override)
        )

    def make_brake(self, query: bool = False, query_override: Optional[QueryResolution] = None) -> MoteusCommand:
        return self._to_command(self._moteus.make_brake(query=query, query_override=query_override))

    def make_zero_velocity(
        self,
        *,
        kd_scale: Optional[float] = None,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
    ) -> MoteusCommand:
        return self._to_command(
            self._moteus.make_zero_velocity(kd_scale=kd_scale, query=query, query_override=query_override)
        )

    def make_stay_within(self, **kwargs: Any) -> MoteusCommand:
        return self._to_command(self._moteus.make_stay_within(**kwargs))

    def make_diagnostic_write(self, data: bytes, channel: int = 1) -> MoteusCommand:
        if len(data) > self.max_diagnostic_write:
            raise ValueError(
                f"Diagnostic write payload too large: {len(data)} > {self.max_diagnostic_write}"
            )
        data_buf = io.BytesIO()
        writer = Writer(data_buf)
        writer.write_int8(STREAM_CLIENT_DATA)
        writer.write_int8(channel)
        writer.write_int8(len(data))
        data_buf.write(data)
        return self._make_command(data_buf.getvalue(), reply_required=False)

    def make_diagnostic_read(self, max_length: int = 48, channel: int = 1) -> MoteusCommand:
        max_length = max(0, min(int(max_length), self.max_diagnostic_write))
        data_buf = io.BytesIO()
        writer = Writer(data_buf)
        writer.write_int8(STREAM_CLIENT_POLL)
        writer.write_int8(channel)
        writer.write_int8(max_length)
        return self._make_command(data_buf.getvalue(), reply_required=True)

    def make_aux_pwm(
        self,
        aux: int,
        channel: int,
        duty: float,
        *,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
    ) -> MoteusCommand:
        """写某路 aux PWM 的占空比 —— 控制台 `auxN pwm <ch> <duty>` 的协议形式。

        `duty` 是 0~1 的比例，与控制台的 `0.5` / `0.2` 同义。寄存器一旦写进去就
        持续输出，**不需要每周期重发**。

        ⚠️ PWM 周期是固件项 `conf set auxN.pwm_period_us`，见 `aux_pwm_register()` 的说明。
        ⚠️ 实测 0x07D 这类寄存器只是**只读镜像**，真正驱动引脚的是控制台命令 ——
           写寄存器不报错但引脚不动。需要驱动抱闸请走控制台通道。
        """
        duty = float(duty)
        if not (0.0 <= duty <= 1.0):
            raise ValueError(f"pwm duty 必须在 0~1, 得到 {duty!r}")
        register = aux_pwm_register(aux, channel)
        # 校验过 (aux, channel) 合法, 拼出来的关键字必然在库的 make_aux_pwm 签名里;
        # 这里再对一次寄存器号, 防止将来 Register 表改动时静默写错引脚。
        keyword = f"{_AUX_PWM_KWARG_PREFIX[int(aux)]}{int(channel)}"
        if int(getattr(Register, keyword.upper())) != register:
            raise ValueError(f"aux pwm 寄存器错位: {keyword} -> {register:#05x}")
        return self._to_command(
            self._moteus.make_aux_pwm(
                **{keyword: duty},
                query=query,
                query_override=query_override,
            )
        )

    # -- 收发 -----------------------------------------------------------------
    def send_command(self, command: MoteusCommand) -> bool:
        return self.send(
            command.arbitration_id,
            list(command.data),
            _is_ext_frame=command.is_extended_id,
            _is_fd=command.is_fd,
            _brs=command.bitrate_switch,
        )

    def send_query(self, query_override: Optional[QueryResolution] = None) -> bool:
        return self.send_command(self.make_query(query_override))

    def send_stop(self, query: bool = False, query_override: Optional[QueryResolution] = None) -> bool:
        return self.send_command(self.make_stop(query=query, query_override=query_override))

    def send_position(self, **kwargs: Any) -> bool:
        return self.send_command(self.make_position(**kwargs))

    def send_current(self, **kwargs: Any) -> bool:
        return self.send_command(self.make_current(**kwargs))

    def send_aux_pwm(
        self, aux: int, channel: int, duty: float, *,
        query: bool = False, query_override: Optional[QueryResolution] = None,
    ) -> bool:
        return self.send_command(
            self.make_aux_pwm(aux, channel, duty, query=query, query_override=query_override)
        )

    def send_diagnostic_write(self, data: bytes, channel: int = 1) -> bool:
        return self.send_command(self.make_diagnostic_write(data=data, channel=channel))

    def send_diagnostic_read(self, max_length: int = 48, channel: int = 1) -> bool:
        return self.send_command(self.make_diagnostic_read(max_length=max_length, channel=channel))

    def _receive_raw(self, timeout: float = 0.0) -> Tuple[Optional[int], Optional[bytes]]:
        result = self.transmitter._receive_can_data(
            timeout=timeout,
            is_ext_frame=None,
            is_fd=True,
            return_msg=True,
        )
        if result is None:
            return None, None
        if len(result) == 3:
            ok, _, msg = result
            if ok and msg is not None:
                return int(msg.arbitration_id), bytes(msg.data)
            return None, None
        if len(result) >= 7:
            arb_id = result[0]
            data = result[1]
            msg = result[-1]
            if msg is not None:
                return int(msg.arbitration_id), bytes(msg.data)
            if arb_id is not None and data is not None:
                return int(arb_id), bytes(data)
        return None, None

    def receive_decode(self, timeout: float = 0.0) -> Tuple[Optional[int], Optional[MoteusResult]]:
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            remaining = max(deadline - time.monotonic(), 0.0) if timeout > 0 else timeout
            arb_id, data = self._receive_raw(timeout=remaining)
            if arb_id is None or data is None:
                return None, None
            if (arb_id & 0x7F) != self.source_id:
                if timeout <= 0:
                    return None, None
                if time.monotonic() >= deadline:
                    return None, None
                continue
            parsed = parse_message(arb_id, data)
            return parsed.id, parsed

    def query(
        self, query_override: Optional[QueryResolution] = None, timeout: float = 0.1
    ) -> Tuple[Optional[int], Optional[MoteusResult]]:
        if not self.send_query(query_override):
            return None, None
        return self.receive_decode(timeout=timeout)

    def set_stop(
        self,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
        timeout: float = 0.1,
    ) -> Union[bool, Tuple[Optional[int], Optional[MoteusResult]]]:
        if not self.send_stop(query=query, query_override=query_override):
            return False if not query else (None, None)
        if query:
            return self.receive_decode(timeout=timeout)
        return True

    def set_position(self, timeout: float = 0.1, **kwargs: Any) -> Union[bool, Tuple[Optional[int], Optional[MoteusResult]]]:
        wants_query = bool(kwargs.get("query", False))
        if not self.send_position(**kwargs):
            return False if not wants_query else (None, None)
        if wants_query:
            return self.receive_decode(timeout=timeout)
        return True

    def set_current(self, timeout: float = 0.1, **kwargs: Any) -> Union[bool, Tuple[Optional[int], Optional[MoteusResult]]]:
        wants_query = bool(kwargs.get("query", False))
        if not self.send_current(**kwargs):
            return False if not wants_query else (None, None)
        if wants_query:
            return self.receive_decode(timeout=timeout)
        return True

    # -- 诊断通道（控制台流）：与 `moteus_tool` 的 tel stop / conf get 同一套协议 ---
    def receive_diagnostic(
        self, timeout: float = 0.0, channel: int = 1
    ) -> Tuple[Optional[int], Optional[bytes]]:
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            remaining = max(deadline - time.monotonic(), 0.0) if timeout > 0 else timeout
            arb_id, data = self._receive_raw(timeout=remaining)
            if arb_id is None or data is None:
                return None, None
            if (arb_id & 0x7F) != self.source_id:
                if timeout <= 0:
                    return None, None
                if time.monotonic() >= deadline:
                    return None, None
                continue
            parsed = parse_diagnostic_data(data, channel=channel)
            if parsed:
                return (arb_id >> 8) & 0x7F, parsed
            if timeout <= 0:
                return None, None
            if time.monotonic() >= deadline:
                return None, None

    def diagnostic_read(
        self, max_length: int = 48, channel: int = 1, timeout: float = 0.1
    ) -> Tuple[Optional[int], Optional[bytes]]:
        if not self.send_diagnostic_read(max_length=max_length, channel=channel):
            return None, None
        return self.receive_diagnostic(timeout=timeout, channel=channel)

    def diagnostic_write(self, data: bytes, channel: int = 1) -> bool:
        return self.send_diagnostic_write(data=data, channel=channel)

    def get_config(
        self,
        path: str,
        *,
        channel: int = 1,
        timeout: float = 0.1,
        idle_timeout: float = 0.5,
        stop_telemetry: bool = False,
    ) -> str:
        stream = DiagnosticStream(
            self, channel=channel, poll_timeout=timeout, idle_timeout=idle_timeout,
        )
        if stop_telemetry:
            stream.stop_telemetry()
        response = stream.command(f"conf get {path}".encode("utf8"), allow_any_response=True)
        return response.decode("utf8").strip()

    def set_config(
        self,
        path: str,
        value: Any,
        *,
        channel: int = 1,
        timeout: float = 0.1,
        idle_timeout: float = 0.5,
        stop_telemetry: bool = False,
    ) -> None:
        stream = DiagnosticStream(
            self, channel=channel, poll_timeout=timeout, idle_timeout=idle_timeout,
        )
        if stop_telemetry:
            stream.stop_telemetry()
        stream.command(f"conf set {path} {value}".encode("utf8"))

    def set_pid_position(
        self,
        *,
        kp: Optional[float] = None,
        ki: Optional[float] = None,
        kd: Optional[float] = None,
        ilimit: Optional[float] = None,
        channel: int = 1,
        timeout: float = 0.1,
        idle_timeout: float = 0.5,
        stop_telemetry: bool = False,
    ) -> None:
        self._set_multiple_configs(
            {
                "servo.pid_position.kp": kp,
                "servo.pid_position.ki": ki,
                "servo.pid_position.kd": kd,
                "servo.pid_position.ilimit": ilimit,
            },
            channel=channel, timeout=timeout, idle_timeout=idle_timeout,
            stop_telemetry=stop_telemetry,
        )

    def set_pid_dq(
        self,
        *,
        kp: Optional[float] = None,
        ki: Optional[float] = None,
        kd: Optional[float] = None,
        channel: int = 1,
        timeout: float = 0.1,
        idle_timeout: float = 0.5,
        stop_telemetry: bool = False,
    ) -> None:
        self._set_multiple_configs(
            {"servo.pid_dq.kp": kp, "servo.pid_dq.ki": ki, "servo.pid_dq.kd": kd},
            channel=channel, timeout=timeout, idle_timeout=idle_timeout,
            stop_telemetry=stop_telemetry,
        )

    def _set_multiple_configs(
        self,
        updates: Dict[str, Optional[float]],
        *,
        channel: int,
        timeout: float,
        idle_timeout: float,
        stop_telemetry: bool,
    ) -> None:
        stream = DiagnosticStream(
            self, channel=channel, poll_timeout=timeout, idle_timeout=idle_timeout,
        )
        if stop_telemetry:
            stream.stop_telemetry()
        for path, value in updates.items():
            if value is None:
                continue
            stream.command(f"conf set {path} {value}".encode("utf8"))


class DiagnosticStream:
    """把控制台的字符流协议(`tel stop` / `conf get` / `conf set`)包成同步接口。"""

    def __init__(
        self,
        controller: MoteusController,
        *,
        channel: int = 1,
        verbose: bool = False,
        poll_timeout: float = 0.1,
        idle_timeout: float = 0.5,
    ):
        self.controller = controller
        self.channel = int(channel)
        self.verbose = bool(verbose)
        self.poll_timeout = float(poll_timeout)
        self.idle_timeout = float(idle_timeout)
        self._read_data = b""

    def write(self, data: bytes) -> None:
        offset = 0
        max_len = self.controller.max_diagnostic_write
        while offset < len(data):
            chunk = data[offset: offset + max_len]
            if not self.controller.send_diagnostic_write(data=chunk, channel=self.channel):
                raise RuntimeError("Failed to send diagnostic write")
            offset += len(chunk)

    def write_message(self, data: Union[str, bytes]) -> None:
        if isinstance(data, str):
            data = data.encode("utf8")
        if self.verbose:
            print(f"> {data}")
        self.write(data + b"\n")

    def flush_read(self, timeout: float = 0.2) -> None:
        self._read_data = b""
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            remaining = max(deadline - time.monotonic(), 0.0)
            if remaining <= 0.0:
                self._read_data = b""
                return
            _, data = self.controller.diagnostic_read(
                max_length=self.controller.max_diagnostic_write,
                channel=self.channel,
                timeout=min(self.poll_timeout, remaining),
            )
            if not data:
                self._read_data = b""
                return

    def stop_telemetry(self) -> None:
        self.write_message(b"tel stop")
        self.flush_read()

    def _poll(self) -> bytes:
        _, data = self.controller.diagnostic_read(
            max_length=self.controller.max_diagnostic_write,
            channel=self.channel,
            timeout=self.poll_timeout,
        )
        if data:
            self._read_data += data
            return data
        return b""

    def _read_maybe_empty_line(self) -> bytes:
        deadline = time.monotonic() + self.idle_timeout
        while b"\n" not in self._read_data and b"\r" not in self._read_data:
            if self._poll():
                continue
            if time.monotonic() >= deadline:
                raise TimeoutError("Timed out waiting for diagnostic response")
            time.sleep(min(0.01, self.poll_timeout))

        first_newline = min(
            (self._read_data.find(c) for c in b"\r\n" if c in self._read_data),
            default=None,
        )
        if first_newline is None:
            raise TimeoutError("Timed out waiting for diagnostic newline")
        result = self._read_data[: first_newline + 1]
        self._read_data = self._read_data[first_newline + 1:]
        return result

    def readline(self) -> bytes:
        while True:
            line = self._read_maybe_empty_line().rstrip()
            if len(line) > 0:
                if self.verbose:
                    print(f"< {line}")
                return line

    def read_until_ok(self) -> bytes:
        result = bytearray()
        while True:
            line = self.readline()
            if line.startswith(b"OK"):
                return bytes(result)
            if line.startswith(b"ERR"):
                raise CommandError(line.decode("latin1"))
            result.extend(line + b"\n")

    def command(self, data: Union[str, bytes], allow_any_response: bool = False) -> bytes:
        self.write_message(data)
        if allow_any_response:
            return self.readline()
        return self.read_until_ok()


MoteusCAN = MoteusController

__all__ = [
    "INT8",
    "INT16",
    "INT32",
    "F32",
    "IGNORE",
    "READ_BASE",
    "REPLY_BASE",
    "NOP",
    "STREAM_CLIENT_DATA",
    "STREAM_SERVER_DATA",
    "STREAM_CLIENT_POLL",
    "Mode",
    "Register",
    "SubframeType",
    "RegisterSubframe",
    "ErrorSubframe",
    "StreamSubframe",
    "QueryResolution",
    "PositionResolution",
    "CurrentResolution",
    "PwmResolution",
    "MoteusCommand",
    "MoteusResult",
    "CommandError",
    "Writer",
    "WriteCombiner",
    "AUX_PWM_REGISTER_RANGE",
    "aux_pwm_register",
    "make_arbitration_id",
    "parse_frame",
    "parse_reply",
    "parse_registers",
    "parse_diagnostic_data",
    "parse_message",
    "scale_register",
    "configure_socketcan",
    "DiagnosticStream",
    "MoteusController",
    "MoteusCAN",
]