"""TZCandleBus: 基于 candle_api 0.0.9 的多通道 can.BusABC 实现

替代 python-can-candle（其一路 Bus 多通道依赖 device 级 wait_for_frame，
C 层存在 lost-wakeup 竞态）。candle_api 0.0.9 没有 wait_for_frame，但
CandleChannel.receive(timeout) 是无竞态的每通道阻塞收，因此：

    每个物理通道一个 reader 线程阻塞调 ch.receive(timeout)，
    收到帧转成 can.Message 后统一放入共享 queue.Queue；
    _recv_internal 只做 queue.get(timeout)。
    queue.Queue 的信号量语义有状态、天然免疫 lost wakeup。

保持 BusABC 接口是硬约束：下游 moteus 的 PythonCan transport 依赖
can.Notifier -> bus.recv。上层契约与 python-can-candle 一致：
- send(msg) 按 msg.channel(int 物理通道号) 路由，None 落第一个已开通道
- recv 返回的 msg.channel 为 int 物理通道号
- 一个 Bus 对象承载一个物理设备的全部通道（上层按 id(bus) 分组）
- shutdown() 幂等

已知限制：recv(None) 无限阻塞期间 shutdown 不会主动唤醒它；
本仓库全部调用路径（CANCommunicator、can.Notifier、moteus）均带有限 timeout。
"""
import time
import queue
import threading
from typing import Any, Dict, List, Optional, Sequence, Union

import can
from can.util import len2dlc

import candle_api as api


def convert_frame(channel: int, frame, hardware_timestamp: bool) -> can.Message:
    # CandleCanFrame -> can.Message 字段映射（移植自 python-can-candle 1.2.3）
    return can.Message(
        timestamp=frame.timestamp if hardware_timestamp else time.monotonic(),
        arbitration_id=frame.can_id,
        is_extended_id=frame.frame_type.extended_id,
        is_remote_frame=frame.frame_type.remote_frame,
        is_error_frame=frame.frame_type.error_frame,
        channel=channel,
        dlc=frame.size,
        data=bytearray(frame),
        is_fd=frame.frame_type.fd,
        is_rx=frame.frame_type.rx,
        bitrate_switch=frame.frame_type.bitrate_switch,
        error_state_indicator=frame.frame_type.error_state_indicator,
    )


class TZCandleBus(can.BusABC):
    """candle_api 0.0.9 后端的多通道共享 Bus。

    Args:
        channel: 物理通道号或其列表（同一物理设备内）。
        serial_number: 设备序列号；None 时取枚举到的第一个设备。
        channel_configs: 每通道覆盖配置 {phy_ch: {bitrate, data_bitrate,
            sample_point, data_sample_point, fd, listen_only, termination}}，
            缺省字段回落到全局参数（与 _init_candle_backend 生成格式一致）。
    """

    _RECV_TIMEOUT = 0.2   # reader 线程 receive 超时（秒），兼顾退出响应与空转开销
    _JOIN_TIMEOUT = 1.0   # shutdown 时等待线程退出的上限

    def __init__(
        self,
        channel: Union[int, Sequence[int]] = 0,
        can_filters=None,
        bitrate: int = 1000000,
        sample_point: float = 87.5,
        data_bitrate: Optional[int] = None,
        data_sample_point: Optional[float] = None,
        fd: bool = False,
        serial_number: Optional[str] = None,
        channel_configs: Optional[Dict[int, Dict[str, Any]]] = None,
        receive_own_messages: bool = False,
        listen_only: bool = False,
        loop_back: bool = False,
        one_shot: bool = False,
        triple_sample: bool = False,
        bit_error_reporting: bool = False,
        hardware_timestamp: bool = False,
        termination: Optional[bool] = None,
        **kwargs,
    ):
        if isinstance(channel, int):
            channels = [channel]
        else:
            channels = [int(c) for c in channel]
        self._channels: List[int] = channels
        self._receive_own_messages = receive_own_messages
        self._hardware_timestamp = hardware_timestamp

        device = None
        for dev in api.list_device():
            if serial_number is None or dev.serial_number == serial_number:
                device = dev
                break
        if device is None:
            raise can.CanInitializationError(
                f"未找到 candle 设备 (serial_number={serial_number})"
            )
        device.open()
        self._device = device

        self._channel_map: Dict[int, Any] = {}
        channel_configs = channel_configs or {}
        try:
            for ch_idx in channels:
                if ch_idx >= len(device):
                    raise can.CanInitializationError(
                        f"通道 {ch_idx} 超出设备通道数 {len(device)}"
                    )
                ch = device[ch_idx]
                cfg = channel_configs.get(ch_idx, {})
                ch_bitrate = cfg.get("bitrate", bitrate)
                ch_fd = cfg.get("fd", fd)
                ch_data_bitrate = cfg.get("data_bitrate", data_bitrate)
                ch_sp = cfg.get("sample_point", sample_point)
                ch_dsp = cfg.get("data_sample_point", data_sample_point)
                ch_listen_only = cfg.get("listen_only", listen_only)
                ch_termination = cfg.get("termination", termination)

                # 确保通道处于停止态再下发位时序
                ch.reset()
                self._apply_bit_timing(
                    ch, ch_idx, ch_fd, ch_bitrate, ch_sp, ch_data_bitrate, ch_dsp
                )

                if ch_termination is not None and ch.feature.termination:
                    ch.set_termination(bool(ch_termination))

                ch.start(
                    fd=ch_fd,
                    listen_only=ch_listen_only,
                    loop_back=loop_back,
                    one_shot=one_shot,
                    triple_sample=triple_sample,
                    hardware_timestamp=hardware_timestamp,
                    bit_error_reporting=bit_error_reporting,
                )
                self._channel_map[ch_idx] = ch
        except Exception:
            try:
                device.close()
            except Exception:
                pass
            raise

        sn = getattr(device, "serial_number", "?")
        self.channel_info = f"TZCandleBus {sn} ch={channels}"
        if fd:
            self._can_protocol = can.CanProtocol.CAN_FD

        self._queue: "queue.Queue[can.Message]" = queue.Queue()
        self._stop_event = threading.Event()
        self._threads: List[threading.Thread] = []

        super().__init__(channel=channel, can_filters=can_filters)

        for ch_idx, ch in self._channel_map.items():
            t = threading.Thread(
                target=self._rx_worker,
                args=(ch_idx, ch),
                name=f"tzcandle-rx-{sn}:{ch_idx}",
                daemon=True,
            )
            t.start()
            self._threads.append(t)

    @staticmethod
    def _apply_bit_timing(ch, ch_idx, ch_fd, ch_bitrate, ch_sp, ch_data_bitrate, ch_dsp):
        # 位时序计算与下发（prop_seg 固定为 1，移植自 python-can-candle 1.2.3）
        prop_seg = 1
        sp = 87.5 if ch_sp is None else float(ch_sp)
        if ch_fd:
            if not ch.feature.fd:
                raise can.CanInitializationError(f"通道 {ch_idx} 不支持 CAN FD")
            dsp = 87.5 if ch_dsp is None else float(ch_dsp)
            if not ch_data_bitrate:
                raise can.CanInitializationError(
                    f"通道 {ch_idx} FD 模式缺少 data_bitrate"
                )
            timing_fd = can.BitTimingFd.from_sample_point(
                f_clock=ch.clock_frequency,
                nom_bitrate=ch_bitrate,
                nom_sample_point=sp,
                data_bitrate=ch_data_bitrate,
                data_sample_point=dsp,
            )
            ch.set_bit_timing(
                prop_seg,
                timing_fd.nom_tseg1 - prop_seg,
                timing_fd.nom_tseg2,
                timing_fd.nom_sjw,
                timing_fd.nom_brp,
            )
            ch.set_data_bit_timing(
                prop_seg,
                timing_fd.data_tseg1 - prop_seg,
                timing_fd.data_tseg2,
                timing_fd.data_sjw,
                timing_fd.data_brp,
            )
        else:
            timing = can.BitTiming.from_sample_point(
                f_clock=ch.clock_frequency,
                bitrate=ch_bitrate,
                sample_point=sp,
            )
            ch.set_bit_timing(
                prop_seg,
                timing.tseg1 - prop_seg,
                timing.tseg2,
                timing.sjw,
                timing.brp,
            )

    def _rx_worker(self, ch_idx: int, ch) -> None:
        # 每通道独立阻塞收；TimeoutError 仅用于周期性检查停止标志
        while not self._stop_event.is_set():
            try:
                frame = ch.receive(self._RECV_TIMEOUT)
            except TimeoutError:
                continue
            except Exception:
                if self._stop_event.is_set():
                    break  # shutdown 期间设备被关闭属正常路径
                time.sleep(0.05)  # 意外错误：避免忙等，稍后重试
                continue
            # 发送回显帧(rx=False)仅在 receive_own_messages 时上抛
            if self._receive_own_messages or frame.frame_type.rx:
                self._queue.put(convert_frame(ch_idx, frame, self._hardware_timestamp))

    def _recv_internal(self, timeout):
        # 返回 False 交由 BusABC 做软件过滤，set_filters([]) 自然可用
        try:
            return self._queue.get(timeout=timeout), False
        except queue.Empty:
            return None, False

    def send(self, msg: can.Message, timeout: Optional[float] = None) -> None:
        # msg.channel 为 None -> 第一个已打开通道；int -> 指定物理通道
        ch_idx = msg.channel if isinstance(msg.channel, int) else self._channels[0]
        ch = self._channel_map.get(ch_idx)
        if ch is None:
            raise can.CanOperationError(f"通道 {ch_idx} 未打开")
        frame = api.CandleCanFrame(
            api.CandleFrameType(
                extended_id=msg.is_extended_id,
                remote_frame=msg.is_remote_frame,
                error_frame=msg.is_error_frame,
                fd=msg.is_fd,
                bitrate_switch=msg.bitrate_switch,
                error_state_indicator=msg.error_state_indicator,
            ),
            msg.arbitration_id,
            len2dlc(msg.dlc),
            bytes(msg.data),
        )
        try:
            ch.send(frame, timeout if timeout is not None else 1.0)
        except TimeoutError as exc:
            raise can.CanOperationError("发送超时") from exc

    def shutdown(self) -> None:
        if self._is_shutdown:
            return
        super().shutdown()
        # 先停 reader 线程，再关设备，避免线程在设备关闭后继续调 receive
        self._stop_event.set()
        for t in self._threads:
            t.join(timeout=self._JOIN_TIMEOUT)
        for ch in self._channel_map.values():
            try:
                ch.reset()
            except Exception:
                pass
        try:
            self._device.close()
        except Exception:
            pass
