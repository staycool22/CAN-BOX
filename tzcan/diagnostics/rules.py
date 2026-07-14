"""诊断规则引擎。"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional

from .models import ChannelDiag, DiagnosticFinding, DiagnosticsSnapshot, LinkState, Severity


@dataclass
class Expectations:
    expected_ids: Dict[int, list[int]] = field(default_factory=dict)
    load_warn_pct: float = 80.0
    jitter_warn_ms: float = 2.0
    freq_ratio_warn: float = 0.9
    no_rx_grace_s: float = 0.5


def _finding(severity: Severity, code: str, channel: Optional[int], message: str, hint: str) -> DiagnosticFinding:
    return DiagnosticFinding(
        severity=severity,
        code=code,
        channel=channel,
        message=message,
        hint=hint,
    )


def _channel_findings(channel_diag: ChannelDiag, expectations: Expectations) -> list[DiagnosticFinding]:
    findings: list[DiagnosticFinding] = []
    channel = channel_diag.channel

    if not channel_diag.is_connected:
        findings.append(
            _finding(Severity.ERROR, "NOT_CONNECTED", channel, f"通道 {channel} 未连接", "检查接口是否已打开、设备是否插好、ip link 是否 up")
        )
        return findings

    if channel_diag.link_state == LinkState.BUS_OFF:
        findings.append(
            _finding(Severity.ERROR, "BUS_OFF", channel, f"通道 {channel} 进入 Bus-Off", "检查波特率、终端电阻、线缆和短路情况，并复位接口")
        )

    if channel_diag.link_state == LinkState.ERROR_PASSIVE:
        findings.append(
            _finding(Severity.WARN, "ERROR_PASSIVE", channel, f"通道 {channel} 总线错误偏多", "检查 120Ω 终端电阻、线缆接触和干扰源")
        )

    if channel_diag.rx_count == 0:
        findings.append(
            _finding(Severity.ERROR, "NO_RX", channel, f"通道 {channel} 收不到任何数据", "检查接线、对端供电、波特率是否一致")
        )

    if channel_diag.error_frame_count > 0:
        findings.append(
            _finding(
                Severity.WARN,
                "ERROR_FRAMES",
                channel,
                f"通道 {channel} 检测到错误帧 {channel_diag.error_frame_count} 个",
                "检查波特率、采样点设置、线缆质量和干扰",
            )
        )

    tec = channel_diag.tec or 0
    rec = channel_diag.rec or 0
    if tec >= 96 or rec >= 96:
        findings.append(
            _finding(Severity.WARN, "HIGH_TEC_REC", channel, f"通道 {channel} 错误计数升高", "关注终端电阻、波特率匹配和总线干扰")
        )

    if channel_diag.bus_load_pct > expectations.load_warn_pct:
        findings.append(
            _finding(
                Severity.WARN,
                "HIGH_LOAD",
                channel,
                f"通道 {channel} 总线负载过高 {channel_diag.bus_load_pct:.1f}%",
                "降低发送频率、缩短数据长度，或减少并发发送",
            )
        )

    if (
        channel_diag.tx_target_hz
        and channel_diag.tx_target_hz > 0
        and channel_diag.tx_achieved_hz is not None
        and channel_diag.tx_achieved_hz < channel_diag.tx_target_hz * expectations.freq_ratio_warn
    ):
        findings.append(
            _finding(
                Severity.WARN,
                "FREQ_UNDERSHOOT",
                channel,
                f"通道 {channel} 发送频率未达标（目标 {channel_diag.tx_target_hz:.1f}Hz，实际 {channel_diag.tx_achieved_hz:.1f}Hz）",
                "检查主机负载、驱动阻塞和总线是否已接近满载",
            )
        )

    if channel_diag.tx_jitter_ms is not None and channel_diag.tx_jitter_ms > expectations.jitter_warn_ms:
        findings.append(
            _finding(
                Severity.INFO,
                "HIGH_JITTER",
                channel,
                f"通道 {channel} 发送周期抖动较大（{channel_diag.tx_jitter_ms:.2f}ms）",
                "检查系统调度抖动，必要时降低频率或使用更稳定的周期发送方式",
            )
        )

    expected_ids = expectations.expected_ids.get(channel, [])
    for expected_id in expected_ids:
        id_diag = channel_diag.per_id.get(expected_id)
        if id_diag is None or id_diag.rx_count == 0:
            findings.append(
                _finding(
                    Severity.ERROR,
                    "NO_RX_FOR_ID",
                    channel,
                    f"设备 0x{expected_id:X} 无应答",
                    "检查该设备 ID 配置、供电和是否在总线上",
                )
            )

    return findings


def evaluate(snapshot: DiagnosticsSnapshot, expectations: Optional[Expectations] = None) -> list[DiagnosticFinding]:
    exp = expectations or Expectations()
    findings: list[DiagnosticFinding] = []
    for channel_diag in snapshot.channels.values():
        findings.extend(_channel_findings(channel_diag, exp))

    if not findings:
        findings.append(_finding(Severity.OK, "ALL_OK", None, "通信正常", ""))
    return findings
