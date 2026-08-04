"""moteus CAN-FD protocol codec for TZCAN.

This module ports the host-side moteus register protocol into the can-box
protocol layer. It focuses on single-bus command encoding and reply parsing,
matching the style of the existing protocol adapters in this repository.
"""

from __future__ import annotations

import enum
import io
import math
import struct
import time
from dataclasses import dataclass, field
from typing import Any, Dict, Iterator, List, NamedTuple, Optional, Tuple, Union

from .base import CANProtocolBase


INT8 = 0
INT16 = 1
INT32 = 2
F32 = 3
IGNORE = 4

WRITE_INT8 = 0x00
WRITE_INT16 = 0x04
WRITE_INT32 = 0x08
WRITE_F32 = 0x0C
READ_BASE = 0x10
REPLY_BASE = 0x20
WRITE_ERROR = 0x30
READ_ERROR = 0x31
STREAM_CLIENT_DATA = 0x40
STREAM_SERVER_DATA = 0x41
STREAM_CLIENT_POLL = 0x42
NOP = 0x50

TYPES = [
    struct.Struct("<b"),
    struct.Struct("<h"),
    struct.Struct("<i"),
    struct.Struct("<f"),
]

TYPES_MAX = [
    127,
    32767,
    2147483647,
    math.nan,
]


class Register(enum.IntEnum):
    MODE = 0x000
    POSITION = 0x001
    VELOCITY = 0x002
    TORQUE = 0x003
    Q_CURRENT = 0x004
    D_CURRENT = 0x005
    ABS_POSITION = 0x006
    POWER = 0x007
    MOTOR_TEMPERATURE = 0x00A
    TRAJECTORY_COMPLETE = 0x00B
    REZERO_STATE = 0x00C
    HOME_STATE = 0x00C
    VOLTAGE = 0x00D
    TEMPERATURE = 0x00E
    FAULT = 0x00F

    VFOC_THETA = 0x018
    VFOC_VOLTAGE = 0x019
    COMMAND_Q_CURRENT = 0x01C
    COMMAND_D_CURRENT = 0x01D
    VFOC_THETA_RATE = 0x01E

    COMMAND_POSITION = 0x020
    COMMAND_VELOCITY = 0x021
    COMMAND_FEEDFORWARD_TORQUE = 0x022
    COMMAND_KP_SCALE = 0x023
    COMMAND_KD_SCALE = 0x024
    COMMAND_POSITION_MAX_TORQUE = 0x025
    COMMAND_STOP_POSITION = 0x026
    COMMAND_TIMEOUT = 0x027
    COMMAND_VELOCITY_LIMIT = 0x028
    COMMAND_ACCEL_LIMIT = 0x029
    COMMAND_FIXED_VOLTAGE_OVERRIDE = 0x02A
    COMMAND_ILIMIT_SCALE = 0x02B
    COMMAND_FIXED_CURRENT_OVERRIDE = 0x02C
    COMMAND_IGNORE_POSITION_BOUNDS = 0x02D

    CONTROL_POSITION = 0x038
    CONTROL_VELOCITY = 0x039
    CONTROL_TORQUE = 0x03A
    POSITION_ERROR = 0x03B
    VELOCITY_ERROR = 0x03C
    TORQUE_ERROR = 0x03D

    COMMAND_WITHIN_LOWER_BOUND = 0x040
    COMMAND_WITHIN_UPPER_BOUND = 0x041
    COMMAND_WITHIN_FEEDFORWARD_TORQUE = 0x042
    COMMAND_WITHIN_KP_SCALE = 0x043
    COMMAND_WITHIN_KD_SCALE = 0x044
    COMMAND_WITHIN_MAX_TORQUE = 0x045
    COMMAND_WITHIN_TIMEOUT = 0x046
    COMMAND_WITHIN_ILIMIT_SCALE = 0x047

    ENCODER_0_POSITION = 0x050
    ENCODER_0_VELOCITY = 0x051
    ENCODER_1_POSITION = 0x052
    ENCODER_1_VELOCITY = 0x053
    ENCODER_2_POSITION = 0x054
    ENCODER_2_VELOCITY = 0x055
    ENCODER_VALIDITY = 0x058

    AUX1_GPIO_COMMAND = 0x05C
    AUX2_GPIO_COMMAND = 0x05D
    AUX1_GPIO_STATUS = 0x05E
    AUX2_GPIO_STATUS = 0x05F

    AUX1_ANALOG_IN1 = 0x060
    AUX1_ANALOG_IN2 = 0x061
    AUX1_ANALOG_IN3 = 0x062
    AUX1_ANALOG_IN4 = 0x063
    AUX1_ANALOG_IN5 = 0x064
    AUX2_ANALOG_IN1 = 0x068
    AUX2_ANALOG_IN2 = 0x069
    AUX2_ANALOG_IN3 = 0x06A
    AUX2_ANALOG_IN4 = 0x06B
    AUX2_ANALOG_IN5 = 0x06C

    MILLISECOND_COUNTER = 0x070
    CLOCK_TRIM = 0x071
    AUX1_PWM_INPUT_PERIOD = 0x072
    AUX1_PWM_INPUT_DUTY_CYCLE = 0x073
    AUX2_PWM_INPUT_PERIOD = 0x074
    AUX2_PWM_INPUT_DUTY_CYCLE = 0x075

    AUX1_PWM1 = 0x076
    AUX1_PWM2 = 0x077
    AUX1_PWM3 = 0x078
    AUX1_PWM4 = 0x079
    AUX1_PWM5 = 0x07A
    AUX2_PWM1 = 0x07B
    AUX2_PWM2 = 0x07C
    AUX2_PWM3 = 0x07D
    AUX2_PWM4 = 0x07E
    AUX2_PWM5 = 0x07F

    MODEL_NUMBER = 0x100
    FIRMWARE_VERSION = 0x101
    REGISTER_MAP_VERSION = 0x102
    MULTIPLEX_ID = 0x110

    SERIAL_NUMBER1 = 0x120
    SERIAL_NUMBER2 = 0x121
    SERIAL_NUMBER3 = 0x122

    REZERO = 0x130
    SET_OUTPUT_NEAREST = 0x130
    SET_OUTPUT_EXACT = 0x131
    REQUIRE_REINDEX = 0x132
    RECAPTURE_POSITION_VELOCITY = 0x133

    DRIVER_FAULT1 = 0x140
    DRIVER_FAULT2 = 0x141


class Mode(enum.IntEnum):
    STOPPED = 0
    FAULT = 1
    PWM = 5
    VOLTAGE = 6
    VOLTAGE_FOC = 7
    VOLTAGE_DQ = 8
    CURRENT = 9
    POSITION = 10
    TIMEOUT = 11
    ZERO_VELOCITY = 12
    STAY_WITHIN = 13
    MEASURE_IND = 14
    BRAKE = 15


class SubframeType(enum.Enum):
    WRITE = 1
    READ = 2
    RESPONSE = 3
    WRITE_ERROR = 4
    READ_ERROR = 5
    STREAM_CLIENT_TO_SERVER = 6
    STREAM_SERVER_TO_CLIENT = 7
    STREAM_CLIENT_POLL_SERVER = 8


class RegisterSubframe(NamedTuple):
    type: SubframeType
    register: int
    resolution: int
    value: Optional[Any]


class ErrorSubframe(NamedTuple):
    type: SubframeType
    register: int
    error_code: int


class StreamSubframe(NamedTuple):
    type: SubframeType
    channel: int
    data: bytes


Subframe = Union[RegisterSubframe, ErrorSubframe, StreamSubframe]


@dataclass
class QueryResolution:
    mode: int = INT8
    position: int = F32
    velocity: int = F32
    torque: int = F32
    q_current: int = IGNORE
    d_current: int = IGNORE
    abs_position: int = IGNORE
    power: int = IGNORE
    motor_temperature: int = IGNORE
    trajectory_complete: int = IGNORE
    rezero_state: int = IGNORE
    home_state: int = IGNORE
    voltage: int = INT8
    temperature: int = INT8
    fault: int = INT8
    aux1_gpio: int = IGNORE
    aux2_gpio: int = IGNORE
    aux1_pwm_input_period_us: int = IGNORE
    aux1_pwm_input_duty_cycle: int = IGNORE
    aux2_pwm_input_period_us: int = IGNORE
    aux2_pwm_input_duty_cycle: int = IGNORE
    _extra: Dict[int, int] = field(default_factory=dict)


@dataclass
class PositionResolution:
    position: int = F32
    velocity: int = F32
    feedforward_torque: int = F32
    kp_scale: int = F32
    kd_scale: int = F32
    maximum_torque: int = F32
    stop_position: int = F32
    watchdog_timeout: int = F32
    velocity_limit: int = F32
    accel_limit: int = F32
    fixed_voltage_override: int = F32
    ilimit_scale: int = F32
    fixed_current_override: int = F32
    ignore_position_bounds: int = F32


@dataclass
class CurrentResolution:
    q_current: int = F32
    d_current: int = F32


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


class CommandError(RuntimeError):
    def __init__(self, message: str):
        super().__init__("Error response:" + message)
        self.message = message


def read_varuint(offset: int, buf: bytes) -> Tuple[Optional[int], int]:
    result = 0
    shift = 0
    for i in range(5):
        if (offset + i) >= len(buf):
            return None, offset + i
        this_byte = buf[offset + i]
        result |= (this_byte & 0x7F) << shift
        shift += 7
        if (this_byte & 0x80) == 0:
            return result, offset + i + 1
    return None, offset + 5


def saturate(value: Any, resolution: int, scale: float) -> Any:
    if not math.isfinite(value):
        if resolution == INT8:
            return -128
        if resolution == INT16:
            return -32768
        if resolution == INT32:
            return -2147483648
        if resolution == F32:
            return value

    scaled = value / scale
    max_value = TYPES_MAX[resolution]
    if resolution != F32:
        if scaled < -float(max_value):
            scaled = -max_value
        elif scaled > float(max_value):
            scaled = max_value
        return int(scaled)
    return scaled


def resolution_size(resolution: int) -> int:
    return [1, 2, 4, 4][resolution]


class Stream:
    def __init__(self, data: bytes):
        self._data = data
        self._offset = 0

    def remaining(self) -> int:
        return len(self._data) - self._offset

    def read_int8(self) -> int:
        value = TYPES[INT8].unpack_from(self._data, self._offset)[0]
        self._offset += 1
        return value

    def read_int16(self) -> int:
        value = TYPES[INT16].unpack_from(self._data, self._offset)[0]
        self._offset += 2
        return value

    def read_int32(self) -> int:
        value = TYPES[INT32].unpack_from(self._data, self._offset)[0]
        self._offset += 4
        return value

    def read_f32(self) -> float:
        value = TYPES[F32].unpack_from(self._data, self._offset)[0]
        self._offset += 4
        return value

    def read_varuint(self) -> int:
        result, self._offset = read_varuint(self._offset, self._data)
        if result is None:
            raise RuntimeError("Invalid varuint")
        return result

    def read_type(self, typecode: int) -> Any:
        if typecode == INT8:
            return self.read_int8()
        if typecode == INT16:
            return self.read_int16()
        if typecode == INT32:
            return self.read_int32()
        if typecode == F32:
            return self.read_f32()
        raise RuntimeError(f"Unknown type: {typecode}")

    def read_bytes(self, count: int) -> bytes:
        result = self._data[self._offset : self._offset + count]
        self._offset += count
        return result


class WriteFrame:
    def __init__(self, buf: io.BytesIO):
        self._buf = buf
        self._size = 0

    def size(self) -> int:
        return self._size

    def write(self, value: Any, resolution: int) -> None:
        self._buf.write(TYPES[resolution].pack(value))
        self._size += TYPES[resolution].size

    def write_int8(self, value: int) -> None:
        self._buf.write(TYPES[INT8].pack(value))
        self._size += 1

    def write_int16(self, value: int) -> None:
        self._buf.write(TYPES[INT16].pack(value))
        self._size += 2

    def write_int32(self, value: int) -> None:
        self._buf.write(TYPES[INT32].pack(value))
        self._size += 4

    def write_f32(self, value: float) -> None:
        self._buf.write(TYPES[F32].pack(value))
        self._size += 4

    def write_varuint(self, value: int) -> None:
        value = int(value)
        while True:
            this_byte = value & 0x7F
            value >>= 7
            this_byte |= 0x80 if value else 0x00
            self._buf.write(bytes([this_byte]))
            self._size += 1
            if value == 0:
                break

    def write_mapped(
        self,
        value: Any,
        int8_scale: float,
        int16_scale: float,
        int32_scale: float,
        resolution: int,
    ) -> None:
        scales = [int8_scale, int16_scale, int32_scale, 1.0]
        self.write(saturate(value, resolution, scales[resolution]), resolution)


class Writer(WriteFrame):
    def write_position(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.01, 0.0001, 0.00001, resolution)

    def write_velocity(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.1, 0.00025, 0.00001, resolution)

    def write_accel(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.05, 0.001, 0.00001, resolution)

    def write_torque(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.5, 0.01, 0.001, resolution)

    def write_pwm(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 1.0 / 127.0, 1.0 / 32767.0, 1.0 / 2147483647.0, resolution)

    def write_voltage(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.5, 0.1, 0.001, resolution)

    def write_temperature(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 1.0, 0.1, 0.001, resolution)

    def write_time(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 0.01, 0.001, 0.000001, resolution)

    def write_current(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 1.0, 0.1, 0.001, resolution)

    def write_power(self, value: Any, resolution: int) -> None:
        self.write_mapped(value, 10.0, 0.05, 0.0001, resolution)

    def write_int(self, value: Any, resolution: int) -> None:
        self.write_mapped(int(value), 1.0, 1.0, 1.0, resolution)


class WriteCombiner:
    def __init__(self, writer: Writer, base_command: int, start_register: int, resolutions: List[int]):
        self.writer = writer
        self.base_command = base_command
        self.start_register = start_register
        self.resolutions = resolutions
        self.reply_size = 0
        self._offset = 0
        self._current_resolution = -1

    def size(self) -> int:
        return len(self.resolutions)

    def maybe_write(self) -> bool:
        this_offset = self._offset
        self._offset += 1

        if self._current_resolution == self.resolutions[this_offset]:
            return self._current_resolution != IGNORE

        new_resolution = self.resolutions[this_offset]
        self._current_resolution = new_resolution
        if new_resolution == IGNORE:
            return False

        count = 1
        idx = this_offset + 1
        while idx < len(self.resolutions) and self.resolutions[idx] == new_resolution:
            idx += 1
            count += 1

        write_command = [0x00, 0x04, 0x08, 0x0C][new_resolution] | self.base_command
        start_size = self.writer.size()
        if count <= 3:
            self.writer.write_int8(write_command + count)
        else:
            self.writer.write_int8(write_command)
            self.writer.write_int8(count)
        self.writer.write_varuint(self.start_register + this_offset)
        end_size = self.writer.size()
        self.reply_size += end_size - start_size
        self.reply_size += count * resolution_size(new_resolution)
        return True


def _nanify(value: Any, resolution: int) -> Any:
    if resolution == INT8 and value == -128:
        return math.nan
    if resolution == INT16 and value == -32768:
        return math.nan
    if resolution == INT32 and value == -2147483648:
        return math.nan
    return value


def _scale_mapped(value: Any, resolution: int, int8_scale: float, int16_scale: float, int32_scale: float) -> Any:
    return _nanify(value, resolution) * [int8_scale, int16_scale, int32_scale, 1.0][resolution]


def _merge_resolutions(a: int, b: int) -> int:
    if a == IGNORE:
        return b
    if b == IGNORE:
        return a
    return max(a, b)


def make_arbitration_id(destination: int, source: int = 0, reply_required: bool = False, can_prefix: int = 0) -> int:
    return (
        (int(destination) & 0x7F)
        | (0x8000 if reply_required else 0)
        | ((int(source) & 0x7F) << 8)
        | ((int(can_prefix) & 0x1FFF) << 16)
    )


def parse_frame(data: bytes) -> Iterator[Subframe]:
    stream = Stream(bytes(data))
    while stream.remaining():
        cmd = stream.read_int8() & 0xFF
        upper = cmd & 0xF0
        maybe_type = (cmd & 0x0C) >> 2
        maybe_num = cmd & 0x03

        if upper == READ_BASE:
            length = maybe_num if maybe_num > 0 else stream.read_varuint()
            if length == 0:
                continue
            current_reg = stream.read_varuint()
            for idx in range(length):
                yield RegisterSubframe(SubframeType.READ, current_reg + idx, maybe_type, None)
        elif upper == WRITE_INT8 or upper == WRITE_INT16 or upper == WRITE_INT32 or upper == WRITE_F32 or upper == REPLY_BASE or upper == 0x24 or upper == 0x28 or upper == 0x2C:
            length = maybe_num if maybe_num > 0 else stream.read_varuint()
            if length == 0:
                continue
            current_reg = stream.read_varuint()
            frame_type = SubframeType.WRITE if upper < REPLY_BASE else SubframeType.RESPONSE
            for idx in range(length):
                yield RegisterSubframe(
                    frame_type,
                    current_reg + idx,
                    maybe_type,
                    stream.read_type(maybe_type),
                )
        elif cmd == WRITE_ERROR or cmd == READ_ERROR:
            register = stream.read_varuint()
            error_code = stream.read_varuint()
            yield ErrorSubframe(
                SubframeType.WRITE_ERROR if cmd == WRITE_ERROR else SubframeType.READ_ERROR,
                register,
                error_code,
            )
        elif cmd == STREAM_CLIENT_DATA:
            channel = stream.read_varuint()
            size = stream.read_varuint()
            yield StreamSubframe(
                SubframeType.STREAM_CLIENT_TO_SERVER,
                channel,
                stream.read_bytes(size),
            )
        elif cmd == STREAM_SERVER_DATA:
            channel = stream.read_varuint()
            size = stream.read_varuint()
            yield StreamSubframe(
                SubframeType.STREAM_SERVER_TO_CLIENT,
                channel,
                stream.read_bytes(size),
            )
        elif cmd == STREAM_CLIENT_POLL:
            channel = stream.read_varuint()
            max_length = stream.read_varuint()
            yield StreamSubframe(
                SubframeType.STREAM_CLIENT_POLL_SERVER,
                channel,
                bytes([max_length]),
            )
        elif cmd == NOP:
            continue
        else:
            break


def scale_register(register: int, resolution: int, value: Any) -> Any:
    if value is None:
        return None
    if register == Register.MODE:
        return int(value)
    if register in (
        Register.POSITION,
        Register.ABS_POSITION,
        Register.CONTROL_POSITION,
        Register.POSITION_ERROR,
        Register.ENCODER_0_POSITION,
        Register.ENCODER_1_POSITION,
        Register.ENCODER_2_POSITION,
        Register.COMMAND_POSITION,
        Register.COMMAND_STOP_POSITION,
        Register.COMMAND_WITHIN_LOWER_BOUND,
        Register.COMMAND_WITHIN_UPPER_BOUND,
    ):
        return _scale_mapped(value, resolution, 0.01, 0.0001, 0.00001)
    if register in (
        Register.VELOCITY,
        Register.CONTROL_VELOCITY,
        Register.VELOCITY_ERROR,
        Register.ENCODER_0_VELOCITY,
        Register.ENCODER_1_VELOCITY,
        Register.ENCODER_2_VELOCITY,
        Register.COMMAND_VELOCITY,
        Register.COMMAND_VELOCITY_LIMIT,
    ):
        return _scale_mapped(value, resolution, 0.1, 0.00025, 0.00001)
    if register in (
        Register.TORQUE,
        Register.CONTROL_TORQUE,
        Register.TORQUE_ERROR,
        Register.COMMAND_FEEDFORWARD_TORQUE,
        Register.COMMAND_POSITION_MAX_TORQUE,
        Register.COMMAND_WITHIN_FEEDFORWARD_TORQUE,
        Register.COMMAND_WITHIN_MAX_TORQUE,
    ):
        return _scale_mapped(value, resolution, 0.5, 0.01, 0.001)
    if register in (Register.Q_CURRENT, Register.D_CURRENT, Register.COMMAND_FIXED_CURRENT_OVERRIDE):
        return _scale_mapped(value, resolution, 1.0, 0.1, 0.001)
    if register == Register.POWER:
        return _scale_mapped(value, resolution, 10.0, 0.05, 0.0001)
    if register in (Register.TRAJECTORY_COMPLETE, Register.REZERO_STATE, Register.HOME_STATE, Register.FAULT):
        return int(value)
    if register == Register.VOLTAGE:
        return _scale_mapped(value, resolution, 0.5, 0.1, 0.001)
    if register in (Register.MOTOR_TEMPERATURE, Register.TEMPERATURE):
        return _scale_mapped(value, resolution, 1.0, 0.1, 0.001)
    if register in (
        Register.COMMAND_KP_SCALE,
        Register.COMMAND_KD_SCALE,
        Register.COMMAND_ILIMIT_SCALE,
        Register.COMMAND_WITHIN_KP_SCALE,
        Register.COMMAND_WITHIN_KD_SCALE,
        Register.COMMAND_WITHIN_ILIMIT_SCALE,
    ):
        return _scale_mapped(value, resolution, 1.0 / 127.0, 1.0 / 32767.0, 1.0 / 2147483647.0)
    if register == Register.COMMAND_TIMEOUT or register == Register.COMMAND_WITHIN_TIMEOUT:
        return _scale_mapped(value, resolution, 0.01, 0.001, 0.000001)
    if register == Register.COMMAND_ACCEL_LIMIT:
        return _scale_mapped(value, resolution, 0.05, 0.001, 0.00001)
    if register == Register.COMMAND_FIXED_VOLTAGE_OVERRIDE:
        return _scale_mapped(value, resolution, 0.5, 0.1, 0.001)
    if register in (
        Register.ENCODER_VALIDITY,
        Register.AUX1_GPIO_COMMAND,
        Register.AUX2_GPIO_COMMAND,
        Register.AUX1_GPIO_STATUS,
        Register.AUX2_GPIO_STATUS,
        Register.MILLISECOND_COUNTER,
        Register.CLOCK_TRIM,
    ):
        return int(value)
    if register in (
        Register.AUX1_PWM_INPUT_PERIOD,
        Register.AUX2_PWM_INPUT_PERIOD,
    ):
        return int(value)
    if register in (
        Register.AUX1_PWM_INPUT_DUTY_CYCLE,
        Register.AUX2_PWM_INPUT_DUTY_CYCLE,
    ) or (Register.AUX1_PWM1 <= register <= Register.AUX2_PWM5):
        return _scale_mapped(value, resolution, 1.0 / 127.0, 1.0 / 32767.0, 1.0 / 2147483647.0)
    return _nanify(value, resolution)


def parse_registers(data: bytes) -> Dict[int, Any]:
    response: Dict[int, Any] = {}
    for subframe in parse_frame(data):
        if isinstance(subframe, RegisterSubframe) and subframe.type == SubframeType.RESPONSE:
            response[subframe.register] = scale_register(subframe.register, subframe.resolution, subframe.value)
    return response


def parse_reply(data: bytes) -> Dict[int, Any]:
    return parse_registers(data)


def parse_diagnostic_data(data: bytes, channel: int = 1) -> bytes:
    response = bytearray()
    for subframe in parse_frame(data):
        if isinstance(subframe, StreamSubframe):
            if subframe.type == SubframeType.STREAM_SERVER_TO_CLIENT and subframe.channel == channel:
                response.extend(subframe.data)
    return bytes(response)


def parse_message(message_or_arbitration_id: Any, data: Optional[bytes] = None) -> MoteusResult:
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


class MoteusController(CANProtocolBase):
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
    ):
        super().__init__(transmitter)
        self.servo_id = int(servo_id)
        self.source_id = int(source_id)
        self.can_prefix = int(can_prefix)
        self.bitrate_switch = bool(bitrate_switch)
        self.query_resolution = query_resolution or QueryResolution()
        self.position_resolution = position_resolution or PositionResolution()
        self.current_resolution = current_resolution or CurrentResolution()
        self._query_data, _ = self._make_query_data()
        self.max_diagnostic_write = 61

    def _make_query_data(self, query_resolution: Optional[QueryResolution] = None) -> Tuple[bytes, int]:
        qr = query_resolution or self.query_resolution
        expected_reply_size = 0
        buf = io.BytesIO()
        writer = Writer(buf)

        c1 = WriteCombiner(
            writer,
            READ_BASE,
            int(Register.MODE),
            [
                qr.mode,
                qr.position,
                qr.velocity,
                qr.torque,
                qr.q_current,
                qr.d_current,
                qr.abs_position,
                qr.power,
            ],
        )
        for _ in range(c1.size()):
            c1.maybe_write()
        expected_reply_size += c1.reply_size

        c2 = WriteCombiner(
            writer,
            READ_BASE,
            int(Register.MOTOR_TEMPERATURE),
            [
                qr.motor_temperature,
                qr.trajectory_complete,
                _merge_resolutions(qr.rezero_state, qr.home_state),
                qr.voltage,
                qr.temperature,
                qr.fault,
            ],
        )
        for _ in range(c2.size()):
            c2.maybe_write()
        expected_reply_size += c2.reply_size

        c3 = WriteCombiner(
            writer,
            READ_BASE,
            int(Register.AUX1_GPIO_STATUS),
            [qr.aux1_gpio, qr.aux2_gpio],
        )
        for _ in range(c3.size()):
            c3.maybe_write()
        expected_reply_size += c3.reply_size

        c4 = WriteCombiner(
            writer,
            READ_BASE,
            int(Register.AUX1_PWM_INPUT_PERIOD),
            [
                qr.aux1_pwm_input_period_us,
                qr.aux1_pwm_input_duty_cycle,
                qr.aux2_pwm_input_period_us,
                qr.aux2_pwm_input_duty_cycle,
            ],
        )
        for _ in range(c4.size()):
            c4.maybe_write()
        expected_reply_size += c4.reply_size

        if qr._extra:
            min_reg = int(min(qr._extra.keys()))
            max_reg = int(max(qr._extra.keys()))
            c5 = WriteCombiner(
                writer,
                READ_BASE,
                min_reg,
                [qr._extra.get(reg, IGNORE) for reg in range(min_reg, max_reg + 1)],
            )
            for _ in range(c5.size()):
                c5.maybe_write()
            expected_reply_size += c5.reply_size

        return buf.getvalue(), expected_reply_size

    def _append_query(self, data_buf: io.BytesIO, query_override: Optional[QueryResolution] = None) -> None:
        if query_override is None:
            data_buf.write(self._query_data)
        else:
            data_buf.write(self._make_query_data(query_override)[0])

    def _make_command(self, payload: bytes, reply_required: bool) -> MoteusCommand:
        arbitration_id = make_arbitration_id(
            self.servo_id,
            source=self.source_id,
            reply_required=reply_required,
            can_prefix=self.can_prefix,
        )
        return MoteusCommand(
            arbitration_id=arbitration_id,
            data=payload,
            is_extended_id=arbitration_id > 0x7FF,
            bitrate_switch=self.bitrate_switch,
        )

    def make_query(self, query_override: Optional[QueryResolution] = None) -> MoteusCommand:
        payload = self._make_query_data(query_override)[0] if query_override is not None else self._query_data
        return self._make_command(payload, reply_required=True)

    def make_stop(self, query: bool = False, query_override: Optional[QueryResolution] = None) -> MoteusCommand:
        data_buf = io.BytesIO()
        writer = Writer(data_buf)
        writer.write_int8(WRITE_INT8 | 0x01)
        writer.write_varuint(Register.MODE)
        writer.write_int8(int(Mode.STOPPED))
        if query:
            self._append_query(data_buf, query_override)
        return self._make_command(data_buf.getvalue(), reply_required=query)

    def make_position(
        self,
        *,
        position: Optional[float] = None,
        velocity: Optional[float] = None,
        feedforward_torque: Optional[float] = None,
        kp_scale: Optional[float] = None,
        kd_scale: Optional[float] = None,
        maximum_torque: Optional[float] = None,
        stop_position: Optional[float] = None,
        watchdog_timeout: Optional[float] = None,
        velocity_limit: Optional[float] = None,
        accel_limit: Optional[float] = None,
        fixed_voltage_override: Optional[float] = None,
        ilimit_scale: Optional[float] = None,
        fixed_current_override: Optional[float] = None,
        ignore_position_bounds: Optional[int] = None,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
    ) -> MoteusCommand:
        pr = self.position_resolution
        data_buf = io.BytesIO()
        writer = Writer(data_buf)

        writer.write_int8(WRITE_INT8 | 0x01)
        writer.write_varuint(Register.MODE)
        writer.write_int8(int(Mode.POSITION))

        resolutions = [
            pr.position if position is not None else IGNORE,
            pr.velocity if velocity is not None else IGNORE,
            pr.feedforward_torque if feedforward_torque is not None else IGNORE,
            pr.kp_scale if kp_scale is not None else IGNORE,
            pr.kd_scale if kd_scale is not None else IGNORE,
            pr.maximum_torque if maximum_torque is not None else IGNORE,
            pr.stop_position if stop_position is not None else IGNORE,
            pr.watchdog_timeout if watchdog_timeout is not None else IGNORE,
            pr.velocity_limit if velocity_limit is not None else IGNORE,
            pr.accel_limit if accel_limit is not None else IGNORE,
            pr.fixed_voltage_override if fixed_voltage_override is not None else IGNORE,
            pr.ilimit_scale if ilimit_scale is not None else IGNORE,
            pr.fixed_current_override if fixed_current_override is not None else IGNORE,
            pr.ignore_position_bounds if ignore_position_bounds is not None else IGNORE,
        ]

        combiner = WriteCombiner(writer, 0x00, int(Register.COMMAND_POSITION), resolutions)
        if combiner.maybe_write():
            writer.write_position(position, pr.position)
        if combiner.maybe_write():
            writer.write_velocity(velocity, pr.velocity)
        if combiner.maybe_write():
            writer.write_torque(feedforward_torque, pr.feedforward_torque)
        if combiner.maybe_write():
            writer.write_pwm(kp_scale, pr.kp_scale)
        if combiner.maybe_write():
            writer.write_pwm(kd_scale, pr.kd_scale)
        if combiner.maybe_write():
            writer.write_torque(maximum_torque, pr.maximum_torque)
        if combiner.maybe_write():
            writer.write_position(stop_position, pr.stop_position)
        if combiner.maybe_write():
            writer.write_time(watchdog_timeout, pr.watchdog_timeout)
        if combiner.maybe_write():
            writer.write_velocity(velocity_limit, pr.velocity_limit)
        if combiner.maybe_write():
            writer.write_accel(accel_limit, pr.accel_limit)
        if combiner.maybe_write():
            writer.write_voltage(fixed_voltage_override, pr.fixed_voltage_override)
        if combiner.maybe_write():
            writer.write_pwm(ilimit_scale, pr.ilimit_scale)
        if combiner.maybe_write():
            writer.write_current(fixed_current_override, pr.fixed_current_override)
        if combiner.maybe_write():
            writer.write_int(ignore_position_bounds, pr.ignore_position_bounds)

        if query:
            self._append_query(data_buf, query_override)
        return self._make_command(data_buf.getvalue(), reply_required=query)

    def make_current(
        self,
        *,
        d_A: Optional[float] = None,
        q_A: Optional[float] = None,
        query: bool = False,
        query_override: Optional[QueryResolution] = None,
    ) -> MoteusCommand:
        cr = self.current_resolution
        data_buf = io.BytesIO()
        writer = Writer(data_buf)

        writer.write_int8(WRITE_INT8 | 0x01)
        writer.write_varuint(Register.MODE)
        writer.write_int8(int(Mode.CURRENT))

        # The moteus current command register block starts with Q then D.
        resolutions = [
            cr.q_current if q_A is not None else IGNORE,
            cr.d_current if d_A is not None else IGNORE,
        ]
        combiner = WriteCombiner(writer, 0x00, int(Register.COMMAND_Q_CURRENT), resolutions)
        if combiner.maybe_write():
            writer.write_current(q_A, cr.q_current)
        if combiner.maybe_write():
            writer.write_current(d_A, cr.d_current)

        if query:
            self._append_query(data_buf, query_override)
        return self._make_command(data_buf.getvalue(), reply_required=query)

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

    def send_diagnostic_write(self, data: bytes, channel: int = 1) -> bool:
        return self.send_command(self.make_diagnostic_write(data=data, channel=channel))

    def send_diagnostic_read(self, max_length: int = 48, channel: int = 1) -> bool:
        return self.send_command(self.make_diagnostic_read(max_length=max_length, channel=channel))

    def send_position(self, **kwargs: Any) -> bool:
        return self.send_command(self.make_position(**kwargs))

    def send_current(self, **kwargs: Any) -> bool:
        return self.send_command(self.make_current(**kwargs))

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

    def receive_diagnostic(self, timeout: float = 0.0, channel: int = 1) -> Tuple[Optional[int], Optional[bytes]]:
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
        self,
        max_length: int = 48,
        channel: int = 1,
        timeout: float = 0.1,
    ) -> Tuple[Optional[int], Optional[bytes]]:
        if not self.send_diagnostic_read(max_length=max_length, channel=channel):
            return None, None
        return self.receive_diagnostic(timeout=timeout, channel=channel)

    def diagnostic_write(self, data: bytes, channel: int = 1) -> bool:
        return self.send_diagnostic_write(data=data, channel=channel)

    def query(self, query_override: Optional[QueryResolution] = None, timeout: float = 0.1) -> Tuple[Optional[int], Optional[MoteusResult]]:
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

    def set_position(
        self,
        timeout: float = 0.1,
        **kwargs: Any,
    ) -> Union[bool, Tuple[Optional[int], Optional[MoteusResult]]]:
        wants_query = bool(kwargs.get("query", False))
        if not self.send_position(**kwargs):
            return False if not wants_query else (None, None)
        if wants_query:
            return self.receive_decode(timeout=timeout)
        return True

    def set_current(
        self,
        timeout: float = 0.1,
        **kwargs: Any,
    ) -> Union[bool, Tuple[Optional[int], Optional[MoteusResult]]]:
        wants_query = bool(kwargs.get("query", False))
        if not self.send_current(**kwargs):
            return False if not wants_query else (None, None)
        if wants_query:
            return self.receive_decode(timeout=timeout)
        return True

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
            self,
            channel=channel,
            poll_timeout=timeout,
            idle_timeout=idle_timeout,
        )
        if stop_telemetry:
            stream.stop_telemetry()
        response = stream.command(
            f"conf get {path}".encode("utf8"),
            allow_any_response=True,
        )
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
            self,
            channel=channel,
            poll_timeout=timeout,
            idle_timeout=idle_timeout,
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
        updates = {
            "servo.pid_position.kp": kp,
            "servo.pid_position.ki": ki,
            "servo.pid_position.kd": kd,
            "servo.pid_position.ilimit": ilimit,
        }
        self._set_multiple_configs(
            updates,
            channel=channel,
            timeout=timeout,
            idle_timeout=idle_timeout,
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
        updates = {
            "servo.pid_dq.kp": kp,
            "servo.pid_dq.ki": ki,
            "servo.pid_dq.kd": kd,
        }
        self._set_multiple_configs(
            updates,
            channel=channel,
            timeout=timeout,
            idle_timeout=idle_timeout,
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
            self,
            channel=channel,
            poll_timeout=timeout,
            idle_timeout=idle_timeout,
        )
        if stop_telemetry:
            stream.stop_telemetry()
        for path, value in updates.items():
            if value is None:
                continue
            stream.command(f"conf set {path} {value}".encode("utf8"))


class DiagnosticStream:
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
            chunk = data[offset : offset + max_len]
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
        self._read_data = self._read_data[first_newline + 1 :]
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
    "RegisterSubframe",
    "ErrorSubframe",
    "StreamSubframe",
    "SubframeType",
    "QueryResolution",
    "PositionResolution",
    "CurrentResolution",
    "MoteusCommand",
    "MoteusResult",
    "CommandError",
    "Writer",
    "WriteCombiner",
    "make_arbitration_id",
    "parse_frame",
    "parse_reply",
    "parse_diagnostic_data",
    "parse_message",
    "DiagnosticStream",
    "MoteusController",
    "MoteusCAN",
]
