from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict
import time

from .communication import create_transport
from .ts_protocol import TSPumpProtocolClient


@dataclass
class PumpInitConfig:
    q12_total_ul_min: float = 20.0
    q2_q1_ratio: float = 0.1
    q3_ul_min: float = 50.0
    q4_ul_min: float = 0.0
    total_volume_ul: float = 1000.0


@dataclass
class PumpFlowState:
    q1_ul_min: float
    q2_ul_min: float
    q3_ul_min: float
    q4_ul_min: float = 0.0

    def has_zero_or_negative(self) -> bool:
        # Allow one of Q1/Q2 to be zero (single-pump mode), but keep
        # negative values and invalid all-zero Q1/Q2 blocked.
        return (
            self.q1_ul_min < 0
            or self.q2_ul_min < 0
            or (self.q1_ul_min <= 0 and self.q2_ul_min <= 0)
            or self.q3_ul_min <= 0
            or self.q4_ul_min < 0
        )


@dataclass
class PumpConnectionConfig:
    transport_name: str = "serial"
    port: str = ""
    addr: int = 1
    baudrate: int = 1200
    timeout: float = 1.0
    parity: str = "E"
    debug: bool = False


class PumpAdapter(ABC):
    @abstractmethod
    def connect(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def is_connected(self) -> bool:
        raise NotImplementedError

    @abstractmethod
    def probe_hardware(self) -> tuple[bool, str]:
        raise NotImplementedError

    @abstractmethod
    def read_snapshot(self) -> dict[str, Any]:
        """Read current pump state + channel params for monitor / init UI."""
        raise NotImplementedError

    @abstractmethod
    def initialize(self, config: PumpInitConfig) -> PumpFlowState:
        raise NotImplementedError

    @abstractmethod
    def apply_flow(self, flow: PumpFlowState) -> None:
        raise NotImplementedError

    @abstractmethod
    def stop_all(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def close(self) -> None:
        raise NotImplementedError


class MockPumpAdapter(PumpAdapter):
    def __init__(self) -> None:
        self._connected = False
        self.last_flow = PumpFlowState(0.0, 0.0, 0.0, 0.0)

    def connect(self) -> None:
        self._connected = True

    def is_connected(self) -> bool:
        return self._connected

    def probe_hardware(self) -> tuple[bool, str]:
        return False, "mock adapter has no physical pump"

    def read_snapshot(self) -> dict[str, Any]:
        return {
            "ok": False,
            "detail": "mock adapter has no physical pump",
            "run_state": None,
            "system_state": None,
            "channels": {},
            "channel_errors": {},
            "timestamp": time.time(),
        }

    def initialize(self, config: PumpInitConfig) -> PumpFlowState:
        self.connect()
        q1 = config.q12_total_ul_min / (1.0 + config.q2_q1_ratio)
        q2 = config.q12_total_ul_min - q1
        self.last_flow = PumpFlowState(q1, q2, config.q3_ul_min, config.q4_ul_min)
        return self.last_flow

    def apply_flow(self, flow: PumpFlowState) -> None:
        self.last_flow = flow

    def stop_all(self) -> None:
        self.last_flow = PumpFlowState(0.0, 0.0, 0.0, 0.0)

    def close(self) -> None:
        self.stop_all()
        self._connected = False


class TSPumpAdapter(PumpAdapter):
    """
    Layered dependency:
    - transport layer: integrated_system.communication.Transport
    - protocol layer: integrated_system.ts_protocol.TSPumpProtocolClient
    - business layer: this adapter
    """

    def __init__(self, conn: PumpConnectionConfig) -> None:
        self.conn = conn
        self._transport = None
        self._client: TSPumpProtocolClient | None = None
        self._total_volume_ul = 1000.0
        self._running_channels: set[int] = set()
        # Keep per-channel syringe code from hardware readback.
        self._syringe_code_by_channel: dict[int, int] = {1: 0x18, 2: 0x18, 3: 0x18, 4: 0x18}

    def connect(self) -> None:
        if self._client is not None and self._client.is_open():
            return
        self._transport = create_transport(
            name=self.conn.transport_name,
            port=self.conn.port,
            baudrate=self.conn.baudrate,
            timeout=self.conn.timeout,
            parity=self.conn.parity,
        )
        self._client = TSPumpProtocolClient(transport=self._transport, debug=self.conn.debug)
        self._client.open()

    def is_connected(self) -> bool:
        return self._client is not None and self._client.is_open()

    def _require_client(self) -> TSPumpProtocolClient:
        if not self.is_connected():
            self.connect()
        assert self._client is not None
        return self._client

    @staticmethod
    def _channel_mask_for_wss(channels: list[int]) -> int:
        # WSS enable bits: bit0~bit3 => CH1~CH4
        mask = 0
        for ch in channels:
            if 1 <= ch <= 4:
                mask |= 1 << (ch - 1)
        return mask & 0x0F

    @staticmethod
    def _sys_run_state(channels: list[int]) -> int:
        # RSE bits: bit1~bit4 => CH1~CH4, bit0 => all_run
        if not channels:
            return 0x00
        state = 0x01
        for ch in channels:
            if 1 <= ch <= 4:
                state |= 1 << ch
        return state & 0xFF

    @staticmethod
    def _channels_from_flow(flow: PumpFlowState) -> list[int]:
        channels: list[int] = []
        if flow.q1_ul_min > 0:
            channels.append(1)
        if flow.q2_ul_min > 0:
            channels.append(2)
        if flow.q3_ul_min > 0:
            channels.append(3)
        if flow.q4_ul_min > 0:
            channels.append(4)
        return channels

    @staticmethod
    def _volume_unit_to_ul(unit_code: int, raw_value: int) -> float:
        scale = {
            1: 0.001,   # nl
            2: 0.01,    # 0.01ul
            3: 0.1,     # 0.1ul
            4: 1.0,     # ul
            5: 10.0,    # 0.01ml
        }.get(int(unit_code), 1.0)
        return float(raw_value) * scale

    @staticmethod
    def _time_unit_to_min(unit_code: int, raw_value: int) -> float:
        scale = {
            1: 1.0 / 600.0,  # 0.1sec
            2: 0.1,          # 0.1min
            3: 6.0,          # 0.1hour
        }.get(int(unit_code), 0.1)
        return float(raw_value) * scale

    def _decode_rsp_profile(self, parsed: dict[str, Any]) -> dict[str, Any]:
        vol_single_ul = self._volume_unit_to_ul(parsed["volume_unit"], parsed["volume_value"])
        repeat_count = max(1, int(parsed.get("repeat_count", 1)))
        total_volume_ul = vol_single_ul * repeat_count

        infuse_min = self._time_unit_to_min(parsed["infuse_time_unit"], parsed["infuse_time_value"])
        flow_ul_min = (total_volume_ul / infuse_min) if infuse_min > 0 else 0.0

        return {
            "channel": int(parsed["channel"]),
            "mode": int(parsed["mode"]),
            "syringe_code": int(parsed["syringe_code"]),
            "volume_value": int(parsed["volume_value"]),
            "volume_unit": int(parsed["volume_unit"]),
            "infuse_time_value": int(parsed["infuse_time_value"]),
            "infuse_time_unit": int(parsed["infuse_time_unit"]),
            "repeat_count": repeat_count,
            "volume_single_ul": vol_single_ul,
            "total_volume_ul": total_volume_ul,
            "infuse_min": infuse_min,
            "flow_ul_min": flow_ul_min,
        }

    def _read_channel_profile(self, channel: int) -> dict[str, Any]:
        client = self._require_client()
        rsp = client.read_run_params(addr=self.conn.addr, channel=channel)
        parsed = rsp.get("parsed") if isinstance(rsp, dict) else None
        if not isinstance(parsed, dict) or parsed.get("cmd") != "RSP":
            raise RuntimeError(f"read channel {channel} params failed: {rsp}")
        info = self._decode_rsp_profile(parsed)
        try:
            self._syringe_code_by_channel[int(channel)] = int(info.get("syringe_code", 0x18)) & 0xFF
        except Exception:
            pass
        return info

    def read_snapshot(self) -> dict[str, Any]:
        snapshot: dict[str, Any] = {
            "ok": False,
            "online": False,
            "ready_for_init": False,
            "detail": "",
            "run_state": None,
            "system_state": None,
            "channels": {},
            "channel_errors": {},
            "timestamp": time.time(),
        }

        try:
            client = self._require_client()
        except Exception as e:
            snapshot["detail"] = f"connect failed: {e}"
            return snapshot

        try:
            rse = client.read_run_state(addr=self.conn.addr)
            p = rse.get("parsed") if isinstance(rse, dict) else None
            if isinstance(p, dict) and p.get("cmd") == "RSE":
                snapshot["run_state"] = p
            else:
                snapshot["detail"] = "read RSE failed"
        except Exception as e:
            snapshot["detail"] = f"read RSE failed: {e}"

        try:
            rss = client.read_system_state(addr=self.conn.addr)
            p = rss.get("parsed") if isinstance(rss, dict) else None
            if isinstance(p, dict) and p.get("cmd") == "RSS":
                snapshot["system_state"] = p
            elif not snapshot["detail"]:
                snapshot["detail"] = "read RSS failed"
        except Exception as e:
            if not snapshot["detail"]:
                snapshot["detail"] = f"read RSS failed: {e}"

        for ch in (1, 2, 3, 4):
            try:
                snapshot["channels"][ch] = self._read_channel_profile(ch)
            except Exception as e:
                snapshot["channel_errors"][ch] = str(e)

        has_rse = snapshot["run_state"] is not None
        has_rss = snapshot["system_state"] is not None
        has_channels = len(snapshot["channels"]) > 0
        snapshot["online"] = bool(has_rse or has_rss)
        snapshot["ready_for_init"] = bool(snapshot["online"])
        snapshot["ok"] = bool(has_rse and has_rss)
        if not snapshot["detail"]:
            if snapshot["ok"] and has_channels:
                snapshot["detail"] = "hardware snapshot read ok"
            elif snapshot["ready_for_init"]:
                snapshot["detail"] = "pump online (partial snapshot)"
            else:
                snapshot["detail"] = "snapshot incomplete"
        return snapshot

    def probe_hardware(self) -> tuple[bool, str]:
        snap = self.read_snapshot()
        if bool(snap.get("ready_for_init")):
            return True, str(snap.get("detail", "ok"))
        errs = snap.get("channel_errors", {})
        ch_err = f", channel_errors={errs}" if errs else ""
        return False, f"{snap.get('detail', 'probe failed')}{ch_err}"

    def _flow_to_infusion_time_0p1min(self, flow_ul_min: float) -> int:
        if flow_ul_min <= 0:
            raise ValueError("flow must be > 0")
        minutes = self._total_volume_ul / flow_ul_min
        return max(1, min(9999, int(round(minutes * 10.0))))

    @staticmethod
    def _encode_time_from_minutes(minutes: float) -> tuple[int, int]:
        m = float(minutes)
        if m <= 0:
            raise ValueError("infusion time must be > 0")

        # unit 1 => 0.1 sec, unit 2 => 0.1 min, unit 3 => 0.1 hour
        candidates: list[tuple[float, int, int, int]] = []
        for unit, factor in ((2, 0.1), (1, 0.1 / 60.0), (3, 6.0)):
            raw = int(round(m / factor))
            if 1 <= raw <= 9999:
                recon = raw * factor
                err = abs(recon - m)
                pref = 0 if unit == 2 else 1
                candidates.append((err, pref, raw, unit))
        if not candidates:
            raise ValueError(f"infusion time out of encodable range: {m:.3f} min")
        _, _, raw, unit = min(candidates, key=lambda x: (x[0], x[1]))
        return int(raw), int(unit)

    def _flow_to_infusion_time_encoded(self, flow_ul_min: float) -> tuple[int, int, float]:
        if flow_ul_min <= 0:
            raise ValueError("flow must be > 0")
        minutes = self._total_volume_ul / flow_ul_min
        raw, unit = self._encode_time_from_minutes(minutes)
        encoded_minutes = self._time_unit_to_min(unit, raw)
        return raw, unit, encoded_minutes

    def _verify_channel_flow(self, channel: int, target_flow_ul_min: float) -> None:
        profile = self._read_channel_profile(channel)
        got = float(profile["flow_ul_min"])
        target = float(target_flow_ul_min)
        target_infuse_min = (self._total_volume_ul / target) if target > 0 else 0.0
        got_infuse_min = float(profile.get("infuse_min", 0.0))

        # Real hardware may quantize flow/time aggressively, so accept either
        # flow match or infusion-time match.
        flow_tol = max(1.0, abs(target) * 0.25)
        time_tol = max(0.10, abs(target_infuse_min) * 0.12)
        flow_ok = abs(got - target) <= flow_tol
        time_ok = target_infuse_min > 0 and abs(got_infuse_min - target_infuse_min) <= time_tol
        if not (flow_ok or time_ok):
            raise RuntimeError(
                "channel {ch} readback mismatch, target_flow={tf:.2f}, got_flow={gf:.2f}, "
                "target_t={tt:.2f}min, got_t={gt:.2f}min".format(
                    ch=channel,
                    tf=target,
                    gf=got,
                    tt=target_infuse_min,
                    gt=got_infuse_min,
                )
            )

    def _write_channel_flow(self, channel: int, flow_ul_min: float, verify: bool = False) -> None:
        if float(flow_ul_min) <= 0:
            return
        client = self._require_client()
        syringe_code = int(self._syringe_code_by_channel.get(int(channel), 0x18)) & 0xFF
        if syringe_code <= 0:
            syringe_code = 0x18
        infuse_t, infuse_unit, encoded_infuse_min = self._flow_to_infusion_time_encoded(flow_ul_min)
        verify_flow = (self._total_volume_ul / encoded_infuse_min) if encoded_infuse_min > 0 else float(flow_ul_min)
        attempts = 4 if verify else 2
        last_error: Exception | None = None

        for i in range(attempts):
            try:
                rsp = client.set_run_params(
                    addr=self.conn.addr,
                    channel=channel,
                    mode=1,
                    syringe_code=syringe_code,
                    volume_value=int(round(self._total_volume_ul)),
                    volume_unit=4,
                    infuse_time_value=infuse_t,
                    infuse_time_unit=infuse_unit,
                    withdraw_time_value=infuse_t,
                    withdraw_time_unit=infuse_unit,
                    repeat_count=1,
                    interval_value=1,
                )

                # Some devices may not return explicit WSP ACK; readback is the final truth.
                if verify:
                    time.sleep(0.10 + 0.08 * i)
                    self._verify_channel_flow(channel=channel, target_flow_ul_min=verify_flow)
                    return

                parsed = rsp.get("parsed") if isinstance(rsp, dict) else None
                if parsed is None:
                    return
                if isinstance(parsed, dict):
                    cmd = str(parsed.get("cmd", "")).upper()
                    if bool(parsed.get("ack")) or cmd == "WSP":
                        return
                return
            except Exception as e:
                last_error = e
                # On verify mode, try direct readback once even after write exception.
                if verify:
                    try:
                        time.sleep(0.10 + 0.08 * i)
                        self._verify_channel_flow(channel=channel, target_flow_ul_min=verify_flow)
                        return
                    except Exception as e2:
                        last_error = e2
                time.sleep(0.08 * (i + 1))

        raise RuntimeError(f"channel {channel} apply/verify failed after {attempts} attempts: {last_error}")

    def _safe_stop_before_init(self) -> None:
        # Ensure we are in a known non-running state before reconfiguring channels.
        try:
            self._write_run_state_verified(target_sys=0x00, target_q=0x00)
            return
        except Exception:
            pass
        try:
            client = self._require_client()
            client.set_run_state(addr=self.conn.addr, sys_runstate=0x00, q_runstate=0x00, cmd_variant="WSE")
        except Exception:
            pass
        try:
            client = self._require_client()
            client.set_run_state(addr=self.conn.addr, sys_runstate=0x00, q_runstate=0x00, cmd_variant="W")
        except Exception:
            pass

    def _readback_flow_state(self, channels: list[int]) -> PumpFlowState:
        q = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        for ch in channels:
            profile = self._read_channel_profile(int(ch))
            q[int(ch)] = float(profile.get("flow_ul_min", 0.0))
        return PumpFlowState(q[1], q[2], q[3], q[4])

    def _write_system_state_verified(
        self,
        enable_mask: int,
        copy_mask: int = 0x00,
        delay_values: list[int] | None = None,
        delay_units: list[int] | None = None,
    ) -> None:
        client = self._require_client()
        if delay_values is None:
            # No start delay by default: synchronous channel start.
            delay_values = [0, 0, 0, 0]
        if delay_units is None:
            delay_units = [0, 0, 0, 0]

        target_mask = int(enable_mask) & 0x0F
        last_enable = -1
        last_copy = -1
        last_error: Exception | None = None
        wrote_once = False

        # Some firmwares are sensitive to delay unit encoding.
        candidate_units = [list(delay_units)]
        if candidate_units[0] != [1, 1, 1, 1]:
            candidate_units.append([1, 1, 1, 1])

        for u in candidate_units:
            for _ in range(3):
                try:
                    client.set_system_state(
                        addr=self.conn.addr,
                        enable_mask=target_mask,
                        copy_mask=int(copy_mask) & 0x0F,
                        delay_values=[int(v) for v in delay_values],
                        delay_units=[int(x) for x in u],
                    )
                    wrote_once = True
                except Exception as e:
                    last_error = e
                    continue

                for delay_s in (0.08, 0.15, 0.25):
                    time.sleep(delay_s)
                    try:
                        rss = client.read_system_state(addr=self.conn.addr)
                        parsed = rss.get("parsed") if isinstance(rss, dict) else None
                        if not isinstance(parsed, dict) or parsed.get("cmd") != "RSS":
                            continue
                        last_enable = int(parsed.get("enable_mask", 0)) & 0x0F
                        last_copy = int(parsed.get("copy_mask", 0)) & 0x0F
                        if last_enable == target_mask:
                            return
                    except Exception as e:
                        last_error = e

        # Some firmware may execute WSS but not return readable RSS.
        # If RSS cannot be read at all after successful write, allow continue.
        # But when RSS is readable and mismatched, fail explicitly.
        if wrote_once and last_enable < 0:
            return

        raise RuntimeError(
            f"system-state verify failed, target_enable=0x{target_mask:02X}, "
            f"actual_enable=0x{last_enable:02X}, actual_copy=0x{last_copy:02X}, last_error={last_error}"
        )

    def _write_run_state_verified(self, target_sys: int, target_q: int = 0) -> None:
        client = self._require_client()
        target_sys = int(target_sys) & 0xFF
        target_q = int(target_q) & 0xFF
        target_mask = target_sys & 0x1E

        last_sys = -1
        last_q = -1
        last_error: Exception | None = None

        for cmd_variant in ("WSE", "W"):
            for delay_s in (0.08, 0.15, 0.25, 0.35):
                try:
                    client.set_run_state(
                        addr=self.conn.addr,
                        sys_runstate=target_sys,
                        q_runstate=target_q,
                        cmd_variant=cmd_variant,
                    )
                except Exception as e:
                    last_error = e
                    continue
                time.sleep(delay_s)
                r = client.read_run_state(addr=self.conn.addr)
                parsed = r.get("parsed") if isinstance(r, dict) else None
                if not isinstance(parsed, dict) or parsed.get("cmd") != "RSE":
                    continue

                sys_state = int(parsed.get("sys_runstate", 0)) & 0xFF
                q_state = int(parsed.get("q_runstate", 0)) & 0xFF
                last_sys, last_q = sys_state, q_state

                if target_sys == 0:
                    if (sys_state & 0x01) == 0:
                        return
                else:
                    if (sys_state & 0x01) != 0:
                        # Strict channel-mask check: running bits must contain
                        # all configured target channels.
                        reported_mask = sys_state & 0x1E
                        if target_mask == 0:
                            return
                        if (reported_mask & target_mask) == target_mask:
                            return

        raise RuntimeError(
            f"run-state verify failed, target_sys=0x{target_sys:02X}, target_q=0x{target_q:02X}, "
            f"actual_sys=0x{last_sys:02X}, actual_q=0x{last_q:02X}, last_error={last_error}"
        )

    @staticmethod
    def _channel_run_mask(channels: list[int]) -> int:
        mask = 0
        for ch in channels:
            if 1 <= int(ch) <= 4:
                mask |= 1 << int(ch)
        return mask & 0x1E

    def _verify_running_channels(self, channels: list[int]) -> None:
        targets = sorted({int(ch) for ch in channels if 1 <= int(ch) <= 4})
        if not targets:
            return

        client = self._require_client()
        target_mask = self._channel_run_mask(targets)
        last_sys = -1
        last_q = -1
        last_error: Exception | None = None

        for _ in range(6):
            try:
                r = client.read_run_state(addr=self.conn.addr)
                parsed = r.get("parsed") if isinstance(r, dict) else None
                if not isinstance(parsed, dict) or parsed.get("cmd") != "RSE":
                    time.sleep(0.10)
                    continue

                sys_state = int(parsed.get("sys_runstate", 0)) & 0xFF
                q_state = int(parsed.get("q_runstate", 0)) & 0xFF
                last_sys, last_q = sys_state, q_state
                if (sys_state & 0x01) == 0:
                    time.sleep(0.10)
                    continue

                reported_mask = sys_state & 0x1E
                if (reported_mask & target_mask) == target_mask:
                    return
            except Exception as e:
                last_error = e
            time.sleep(0.12)

        missing = []
        if last_sys >= 0:
            reported_mask = last_sys & 0x1E
            for ch in targets:
                bit = 1 << ch
                if reported_mask != 0 and (reported_mask & bit) == 0:
                    missing.append(ch)

        missing_text = ",".join(f"CH{ch}" for ch in missing) if missing else "unknown"
        raise RuntimeError(
            f"running-channel verify failed, missing={missing_text}, "
            f"target_mask=0x{target_mask:02X}, actual_sys=0x{last_sys:02X}, "
            f"actual_q=0x{last_q:02X}, last_error={last_error}"
        )

    def _start_channels_compat(self, channels: list[int]) -> None:
        targets = sorted({int(ch) for ch in channels if 1 <= int(ch) <= 4})
        if not targets:
            self._write_run_state_verified(target_sys=0x00, target_q=0x00)
            self._running_channels = set()
            return

        # Enforce simultaneous start: only full target-channel mask is allowed.
        # No staged per-channel start to avoid CH1 first / CH2 delayed behavior.
        target_sys = self._sys_run_state(targets)
        last_error: Exception | None = None
        for _ in range(3):
            try:
                self._write_run_state_verified(target_sys=target_sys, target_q=0)
                self._verify_running_channels(targets)
                self._running_channels = set(targets)
                return
            except Exception as e:
                last_error = e
                time.sleep(0.12)

        raise RuntimeError(f"synchronous multi-channel start failed: {last_error}")

    def initialize(self, config: PumpInitConfig) -> PumpFlowState:
        self.connect()
        self._total_volume_ul = float(config.total_volume_ul)
        self._running_channels = set()

        # Refresh per-channel syringe codes before parameter download.
        self.read_snapshot()

        q1 = config.q12_total_ul_min / (1.0 + config.q2_q1_ratio)
        q2 = config.q12_total_ul_min - q1
        flow = PumpFlowState(q1, q2, config.q3_ul_min, config.q4_ul_min)
        channels = self._channels_from_flow(flow)
        if not channels:
            raise RuntimeError("no active channel to initialize")

        # 0) Stop first, then configure, to avoid partial-running residue.
        self._safe_stop_before_init()

        # 1) write channel params and read back verify in init stage.
        if 1 in channels:
            self._write_channel_flow(1, flow.q1_ul_min, verify=True)
        if 2 in channels:
            self._write_channel_flow(2, flow.q2_ul_min, verify=True)
        if 3 in channels:
            self._write_channel_flow(3, flow.q3_ul_min, verify=True)
        if 4 in channels:
            self._write_channel_flow(4, flow.q4_ul_min, verify=True)

        # 2) enable channels.
        self._write_system_state_verified(
            enable_mask=self._channel_mask_for_wss(channels),
            copy_mask=0x00,
            delay_values=[0, 0, 0, 0],
            delay_units=[0, 0, 0, 0],
        )

        # 3) start and verify run-state.
        self._start_channels_compat(channels)

        # 4) readback after start and expose actual flows to upper layer.
        actual = self._readback_flow_state(channels)

        # Ensure CH1/CH2 user-set values are truly applied (within practical tolerance).
        for ch, target in ((1, flow.q1_ul_min), (2, flow.q2_ul_min), (3, flow.q3_ul_min), (4, flow.q4_ul_min)):
            if target <= 0:
                continue
            got = {1: actual.q1_ul_min, 2: actual.q2_ul_min, 3: actual.q3_ul_min, 4: actual.q4_ul_min}[ch]
            tol = max(1.0, abs(float(target)) * 0.25)
            if abs(float(got) - float(target)) > tol:
                raise RuntimeError(
                    f"channel {ch} flow not applied as requested, target={target:.2f}, got={got:.2f}, tol={tol:.2f}"
                )

        return actual

    def apply_flow(self, flow: PumpFlowState) -> None:
        if flow.has_zero_or_negative():
            raise ValueError("contains <=0 flow")
        channels = self._channels_from_flow(flow)
        if flow.q1_ul_min > 0:
            self._write_channel_flow(1, flow.q1_ul_min, verify=False)
        if flow.q2_ul_min > 0:
            self._write_channel_flow(2, flow.q2_ul_min, verify=False)
        if flow.q3_ul_min > 0:
            self._write_channel_flow(3, flow.q3_ul_min, verify=False)
        if flow.q4_ul_min > 0:
            self._write_channel_flow(4, flow.q4_ul_min, verify=False)

        # Re-assert active channels when channel-set changes, avoid only-CH1 residue.
        if set(channels) != self._running_channels:
            self._write_system_state_verified(
                enable_mask=self._channel_mask_for_wss(channels),
                copy_mask=0x00,
                delay_values=[0, 0, 0, 0],
                delay_units=[0, 0, 0, 0],
            )
            self._start_channels_compat(channels)

    def stop_all(self) -> None:
        if self._client is None:
            return
        try:
            self._write_run_state_verified(target_sys=0x00, target_q=0x00)
        except Exception:
            try:
                self._client.set_run_state(addr=self.conn.addr, sys_runstate=0x00, q_runstate=0x00)
            except Exception:
                pass
        self._running_channels = set()

    def close(self) -> None:
        if self._client is not None:
            try:
                self.stop_all()
            finally:
                self._client.close()
        self._client = None
        self._transport = None


PumpAdapterBuilder = Callable[..., PumpAdapter]
_ADAPTER_REGISTRY: Dict[str, PumpAdapterBuilder] = {}


def register_pump_adapter(name: str, builder: PumpAdapterBuilder) -> None:
    key = str(name).strip().lower()
    if not key:
        raise ValueError("adapter name cannot be empty")
    _ADAPTER_REGISTRY[key] = builder


def _build_ts_adapter(**kwargs) -> PumpAdapter:
    conn = PumpConnectionConfig(
        transport_name=str(kwargs.get("transport_name", "serial")),
        port=str(kwargs.get("port", "")),
        addr=int(kwargs.get("addr", 1)),
        baudrate=int(kwargs.get("baudrate", 1200)),
        timeout=float(kwargs.get("timeout", 1.0)),
        parity=str(kwargs.get("parity", "E")),
        debug=bool(kwargs.get("debug", False)),
    )
    return TSPumpAdapter(conn=conn)


def _build_mock_adapter(**kwargs) -> PumpAdapter:
    return MockPumpAdapter()


register_pump_adapter("ts", _build_ts_adapter)
register_pump_adapter("mock", _build_mock_adapter)


def create_pump_adapter(
    adapter_name: str,
    project_dir: Path,
    port: str = "",
    addr: int = 1,
    baudrate: int = 1200,
    timeout: float = 1.0,
    debug: bool = False,
    transport_name: str = "serial",
    parity: str = "E",
) -> PumpAdapter:
    _ = project_dir
    name = str(adapter_name).strip().lower()
    builder = _ADAPTER_REGISTRY.get(name)
    if builder is None:
        known = ", ".join(sorted(_ADAPTER_REGISTRY.keys()))
        raise ValueError(f"unknown pump adapter '{adapter_name}', available: {known}")
    return builder(
        port=port,
        addr=addr,
        baudrate=baudrate,
        timeout=timeout,
        debug=debug,
        transport_name=transport_name,
        parity=parity,
    )
