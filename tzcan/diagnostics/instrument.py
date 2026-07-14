"""传输器透明埋点。"""

from __future__ import annotations

from typing import Any

from .hub import DiagnosticsHub


def make_instrumented(device_cls, hub: DiagnosticsHub):
    """返回带诊断埋点的传输器子类。"""

    class _Instrumented(device_cls):
        def _send_can_data(self, send_id, data_list, is_ext_frame=False, is_fd=False, brs=0, esi=0):
            ok = super()._send_can_data(send_id, data_list, is_ext_frame, is_fd, brs, esi)
            hub.on_tx(
                self.channel_handle,
                arbitration_id=send_id,
                data_len=len(data_list or []),
                is_fd=bool(is_fd),
                brs=bool(brs),
                is_extended=bool(is_ext_frame),
                ok=bool(ok),
            )
            return ok

        def _receive_can_data(self, *args, **kwargs):
            result = super()._receive_can_data(*args, **kwargs)
            hub.on_rx_result(self.channel_handle, result)
            return result

    _Instrumented.__name__ = f"Instrumented{device_cls.__name__}"
    return _Instrumented


class _ObservedTransmitter:
    def __init__(self, transmitter: Any, hub: DiagnosticsHub):
        self._transmitter = transmitter
        self._hub = hub

    def __getattr__(self, item):
        return getattr(self._transmitter, item)

    def _send_can_data(self, send_id, data_list, is_ext_frame=False, is_fd=False, brs=0, esi=0):
        ok = self._transmitter._send_can_data(send_id, data_list, is_ext_frame, is_fd, brs, esi)
        self._hub.on_tx(
            self._transmitter.channel_handle,
            arbitration_id=send_id,
            data_len=len(data_list or []),
            is_fd=bool(is_fd),
            brs=bool(brs),
            is_extended=bool(is_ext_frame),
            ok=bool(ok),
        )
        return ok

    def _receive_can_data(self, *args, **kwargs):
        result = self._transmitter._receive_can_data(*args, **kwargs)
        self._hub.on_rx_result(self._transmitter.channel_handle, result)
        return result


def observe(transmitter: Any, hub: DiagnosticsHub | None = None):
    """临时包装一个已存在的传输器实例。"""
    if hub is None:
        channel = getattr(transmitter, "channel_id", None)
        channel_handle = getattr(transmitter, "channel_handle", None)
        channel_name = getattr(channel_handle, "channel", None)
        if channel is None and isinstance(channel_name, str) and channel_name.startswith("can") and channel_name[3:].isdigit():
            channel = int(channel_name[3:])
        if channel is None:
            channel = 0
        diag_hub = DiagnosticsHub(
            backend="",
            channels=[int(channel)],
            channel_names={int(channel): str(channel_name or channel)},
        )
    else:
        diag_hub = hub
    return _ObservedTransmitter(transmitter, diag_hub)
