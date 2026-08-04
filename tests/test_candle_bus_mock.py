"""TZCandleBus mock 冒烟测试（无硬件，Linux 可直接运行）
用法：
  python3 tests/test_candle_bus_mock.py

在导入 tzcan 之前向 sys.modules 注入假 candle_api 模块，
复刻 candle_api 0.0.9 的关键语义（receive(timeout) 超时抛 TimeoutError、
帧支持 buffer 协议），验证：多通道 Queue 复用、echo 过滤、send 路由、
位时序下发、shutdown 不死锁、recv 超时。
"""
import os
import sys
import queue
import time
import types

# ---------------------------------------------------------------------------
# 假 candle_api 模块（必须在 import tzcan 之前注入）
# ---------------------------------------------------------------------------

class FakeFrameType:
    def __init__(self, rx=False, extended_id=False, remote_frame=False,
                 error_frame=False, fd=False, bitrate_switch=False,
                 error_state_indicator=False):
        self.rx = rx
        self.extended_id = extended_id
        self.remote_frame = remote_frame
        self.error_frame = error_frame
        self.fd = fd
        self.bitrate_switch = bitrate_switch
        self.error_state_indicator = error_state_indicator


class FakeFrame(bytearray):
    # 继承 bytearray 使 bytearray(frame) 直接得到数据（复刻 buffer 协议）
    def __init__(self, frame_type, can_id, can_dlc, data):
        super().__init__(data)
        self.frame_type = frame_type
        self.can_id = can_id
        self.can_dlc = can_dlc
        self.timestamp = time.time()

    def __new__(cls, frame_type, can_id, can_dlc, data):
        return super().__new__(cls, data)

    @property
    def size(self):
        return len(self)


class FakeChannel:
    clock_frequency = 80_000_000

    def __init__(self):
        self.feature = types.SimpleNamespace(fd=True, termination=True)
        self.rx_queue = queue.Queue()
        self.sent = []
        self.send_raises_timeout = False
        self.calls = []  # [(方法名, 参数字典)]

    def reset(self):
        self.calls.append(("reset", {}))

    def start(self, **kw):
        self.calls.append(("start", kw))

    def set_bit_timing(self, prop_seg, phase_seg1, phase_seg2, sjw, brp):
        self.calls.append(("set_bit_timing", dict(
            prop_seg=prop_seg, phase_seg1=phase_seg1,
            phase_seg2=phase_seg2, sjw=sjw, brp=brp)))

    def set_data_bit_timing(self, prop_seg, phase_seg1, phase_seg2, sjw, brp):
        self.calls.append(("set_data_bit_timing", dict(
            prop_seg=prop_seg, phase_seg1=phase_seg1,
            phase_seg2=phase_seg2, sjw=sjw, brp=brp)))

    def set_termination(self, enable):
        self.calls.append(("set_termination", {"enable": enable}))

    def receive(self, timeout):
        try:
            return self.rx_queue.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutError("receive timeout")

    def send(self, frame, timeout):
        if self.send_raises_timeout:
            raise TimeoutError("send timeout")
        self.sent.append(frame)

    def named_calls(self, name):
        return [kw for n, kw in self.calls if n == name]


class FakeDevice:
    def __init__(self, serial_number="MOCKSN01", channel_count=2):
        self.serial_number = serial_number
        self._channels = [FakeChannel() for _ in range(channel_count)]
        self.opened = False
        self.closed = False

    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    def __len__(self):
        return len(self._channels)

    def __getitem__(self, i):
        return self._channels[i]


_devices = []
fake_api = types.ModuleType("candle_api")
fake_api.list_device = lambda: list(_devices)
fake_api.CandleFrameType = FakeFrameType
fake_api.CandleCanFrame = FakeFrame
sys.modules["candle_api"] = fake_api

try:
    from tzcan.devices.candle_bus import TZCandleBus
except ImportError:
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
    from tzcan.devices.candle_bus import TZCandleBus

import can


# ---------------------------------------------------------------------------
# 工具函数
# ---------------------------------------------------------------------------

def make_rx_frame(can_id, data, rx=True, fd=False):
    return FakeFrame(FakeFrameType(rx=rx, fd=fd), can_id, len(data), bytes(data))


def new_device(channel_count=2):
    dev = FakeDevice(channel_count=channel_count)
    _devices[:] = [dev]
    return dev


# ---------------------------------------------------------------------------
# 用例
# ---------------------------------------------------------------------------

def test_multichannel_recv():
    """多通道复用：两个通道的帧都进同一个 recv，msg.channel 正确"""
    dev = new_device()
    bus = TZCandleBus(channel=[0, 1], bitrate=500000)
    try:
        dev[0].rx_queue.put(make_rx_frame(0x100, [0xAA]))
        dev[1].rx_queue.put(make_rx_frame(0x200, [0xBB, 0xCC]))
        got = {}
        for _ in range(2):
            msg = bus.recv(timeout=1.0)
            assert msg is not None, "应在超时前收到帧"
            got[msg.channel] = msg
        assert got[0].arbitration_id == 0x100 and bytes(got[0].data) == b"\xAA"
        assert got[1].arbitration_id == 0x200 and bytes(got[1].data) == b"\xBB\xCC"
    finally:
        bus.shutdown()


def test_echo_filter():
    """echo 过滤：rx=False 回显帧默认丢弃，receive_own_messages=True 时上抛"""
    dev = new_device()
    bus = TZCandleBus(channel=[0], bitrate=500000)
    try:
        dev[0].rx_queue.put(make_rx_frame(0x111, [1], rx=False))
        assert bus.recv(timeout=0.3) is None, "默认不应收到回显帧"
    finally:
        bus.shutdown()

    dev = new_device()
    bus = TZCandleBus(channel=[0], bitrate=500000, receive_own_messages=True)
    try:
        dev[0].rx_queue.put(make_rx_frame(0x111, [1], rx=False))
        msg = bus.recv(timeout=1.0)
        assert msg is not None and msg.is_rx is False
    finally:
        bus.shutdown()


def test_send_routing():
    """send 路由：channel=1 落通道 1，None 落第一个通道，超时转 CanOperationError"""
    dev = new_device()
    bus = TZCandleBus(channel=[0, 1], bitrate=500000)
    try:
        bus.send(can.Message(arbitration_id=0x123, data=[1, 2], channel=1,
                             is_extended_id=False))
        assert len(dev[1].sent) == 1 and dev[1].sent[0].can_id == 0x123
        assert len(dev[0].sent) == 0

        bus.send(can.Message(arbitration_id=0x456, data=[3], channel=None,
                             is_extended_id=False))
        assert len(dev[0].sent) == 1 and dev[0].sent[0].can_id == 0x456

        dev[0].send_raises_timeout = True
        try:
            bus.send(can.Message(arbitration_id=0x789, data=[], channel=0,
                                 is_extended_id=False))
            raise AssertionError("send 超时应抛 CanOperationError")
        except can.CanOperationError:
            pass
    finally:
        bus.shutdown()


def test_bit_timing():
    """位时序：prop_seg=1、字段为正整数；fd 时下发 data 时序；每通道覆盖生效"""
    dev = new_device()
    bus = TZCandleBus(
        channel=[0, 1], bitrate=500000, fd=True, data_bitrate=2000000,
        channel_configs={1: {"bitrate": 1000000, "data_bitrate": 5000000,
                             "fd": True}},
    )
    try:
        for ch in (dev[0], dev[1]):
            nom = ch.named_calls("set_bit_timing")
            dat = ch.named_calls("set_data_bit_timing")
            assert len(nom) == 1 and len(dat) == 1, "FD 模式应各下发一次 nom/data 时序"
            for kw in (nom[0], dat[0]):
                assert kw["prop_seg"] == 1
                for k in ("phase_seg1", "phase_seg2", "sjw", "brp"):
                    assert isinstance(kw[k], int) and kw[k] > 0, f"{k} 应为正整数"
        # 通道 1 覆盖了 bitrate，nom 时序应与通道 0 不同
        assert dev[0].named_calls("set_bit_timing") != dev[1].named_calls("set_bit_timing"), \
            "channel_configs 覆盖 bitrate 后两通道时序应不同"
        # start 参数携带 fd=True
        assert dev[0].named_calls("start")[0]["fd"] is True
    finally:
        bus.shutdown()


def test_shutdown_no_deadlock():
    """shutdown：持续来帧下限时返回、线程退出、reset/close 被调、幂等"""
    dev = new_device()
    bus = TZCandleBus(channel=[0, 1], bitrate=500000)
    # 持续注入帧模拟高负载
    for _ in range(200):
        dev[0].rx_queue.put(make_rx_frame(0x1, [0]))
        dev[1].rx_queue.put(make_rx_frame(0x2, [0]))
    t0 = time.time()
    bus.shutdown()
    elapsed = time.time() - t0
    assert elapsed < 2.0, f"shutdown 耗时 {elapsed:.2f}s，疑似死锁"
    for t in bus._threads:
        assert not t.is_alive(), "reader 线程应已退出"
    assert dev.closed, "device.close 应被调用"
    for ch in (dev[0], dev[1]):
        assert ("reset", {}) in ch.calls[1:], "shutdown 应 reset 通道"
    bus.shutdown()  # 幂等：二次调用不抛异常


def test_recv_timeout():
    """recv 超时：空队列按时返回 None"""
    new_device()
    bus = TZCandleBus(channel=[0], bitrate=500000)
    try:
        t0 = time.time()
        assert bus.recv(timeout=0.2) is None
        elapsed = time.time() - t0
        assert 0.15 < elapsed < 1.0, f"recv 超时耗时异常: {elapsed:.2f}s"
    finally:
        bus.shutdown()


def main():
    tests = [
        test_multichannel_recv,
        test_echo_filter,
        test_send_routing,
        test_bit_timing,
        test_shutdown_no_deadlock,
        test_recv_timeout,
    ]
    failed = 0
    for fn in tests:
        try:
            fn()
            print(f"✅ {fn.__name__}")
        except Exception as e:
            failed += 1
            import traceback
            traceback.print_exc()
            print(f"❌ {fn.__name__}: {e}")
    print(f"\n{len(tests) - failed}/{len(tests)} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
