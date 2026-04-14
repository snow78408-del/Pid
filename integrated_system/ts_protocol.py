from __future__ import annotations

from typing import Any, Dict, List, Optional
import time

from .communication import Transport

FLAG = 0xE9
ESC = 0xE8

CMD_WSP = [0x57, 0x53, 0x50]  # WSP
CMD_RSP = [0x52, 0x53, 0x50]  # RSP
CMD_WSS = [0x57, 0x53, 0x53]  # WSS
CMD_RSS = [0x52, 0x53, 0x53]  # RSS
CMD_W = [0x57]  # W
CMD_WSE = [0x57, 0x53, 0x45]  # WSE
CMD_RSE = [0x52, 0x53, 0x45]  # RSE


def u16_be(value: int) -> List[int]:
    if not (0 <= value <= 0xFFFF):
        raise ValueError(f"value out of range for u16: {value}")
    return [(value >> 8) & 0xFF, value & 0xFF]


def calc_fcs(addr: int, length: int, pdu: List[int]) -> int:
    x = addr ^ length
    for b in pdu:
        x ^= b
    return x & 0xFF


def escape_bytes(data: List[int]) -> List[int]:
    out: List[int] = []
    for b in data:
        if b == ESC:
            out.extend([ESC, 0x00])
        elif b == FLAG:
            out.extend([ESC, 0x01])
        else:
            out.append(b)
    return out


def unescape_bytes(data: bytes | List[int]) -> List[int]:
    src = list(data)
    out: List[int] = []
    i = 0
    while i < len(src):
        if src[i] != ESC:
            out.append(src[i])
            i += 1
            continue
        if i + 1 >= len(src):
            raise ValueError("incomplete escaped bytes")
        nxt = src[i + 1]
        if nxt == 0x00:
            out.append(ESC)
        elif nxt == 0x01:
            out.append(FLAG)
        else:
            raise ValueError(f"invalid escaped byte pair: E8 {nxt:02X}")
        i += 2
    return out


def build_frame(addr: int, pdu: List[int]) -> bytes:
    if not (1 <= addr <= 31):
        raise ValueError("addr must be in range 1..31")
    if len(pdu) > 255:
        raise ValueError("pdu length must be <= 255")
    length = len(pdu)
    fcs = calc_fcs(addr, length, pdu)
    body = [addr, length] + pdu + [fcs]
    escaped = escape_bytes(body)
    return bytes([FLAG] + escaped)


def parse_frame(raw: bytes) -> Dict[str, Any]:
    if not raw:
        raise ValueError("empty frame")
    if raw[0] != FLAG:
        raise ValueError(f"invalid frame header: {raw[0]:02X}")

    body = unescape_bytes(raw[1:])
    if len(body) < 3:
        raise ValueError("frame too short")

    addr = body[0]
    length = body[1]
    expected_len = 2 + length + 1
    if len(body) != expected_len:
        raise ValueError(f"length mismatch, pdu_len={length}, actual={len(body)-3}")

    pdu = body[2 : 2 + length]
    fcs_recv = body[-1]
    fcs_calc = calc_fcs(addr, length, pdu)
    if fcs_recv != fcs_calc:
        raise ValueError(f"fcs mismatch, recv={fcs_recv:02X}, calc={fcs_calc:02X}")

    return {
        "addr": addr,
        "len": length,
        "pdu": pdu,
        "fcs": fcs_recv,
        "raw_unescaped": bytes([FLAG] + body),
    }


def pdu_read_run_state() -> List[int]:
    return CMD_RSE.copy()


def pdu_set_run_state(sys_runstate: int, q_runstate: int, cmd_variant: str = "W") -> List[int]:
    cmd = str(cmd_variant).strip().upper()
    if cmd == "WSE":
        return CMD_WSE + [sys_runstate & 0xFF, q_runstate & 0xFF]
    if cmd == "W":
        return CMD_W + [sys_runstate & 0xFF, q_runstate & 0xFF]
    raise ValueError(f"unsupported run-state command variant: {cmd_variant}")


def pdu_read_system_state() -> List[int]:
    return CMD_RSS.copy()


def pdu_set_system_state(
    enable_mask: int,
    copy_mask: int,
    delay_values: List[int],
    delay_units: List[int],
) -> List[int]:
    if len(delay_values) != 4 or len(delay_units) != 4:
        raise ValueError("delay_values and delay_units must each contain 4 items")

    pdu = CMD_WSS + [enable_mask & 0xFF, copy_mask & 0xFF]
    for v in delay_values:
        pdu.extend(u16_be(int(v)))
    pdu.extend([int(u) & 0xFF for u in delay_units])
    return pdu


def pdu_read_run_params(channel: int) -> List[int]:
    return CMD_RSP + [channel & 0xFF]


def pdu_set_run_params(
    channel: int,
    mode: int,
    syringe_code: int,
    volume_value: int,
    volume_unit: int,
    infuse_time_value: int,
    infuse_time_unit: int,
    withdraw_time_value: int,
    withdraw_time_unit: int,
    repeat_count: int,
    interval_value: int,
) -> List[int]:
    return (
        CMD_WSP
        + [channel & 0xFF]
        + [mode & 0xFF]
        + [syringe_code & 0xFF]
        + u16_be(volume_value)
        + [volume_unit & 0xFF]
        + u16_be(infuse_time_value)
        + [infuse_time_unit & 0xFF]
        + u16_be(withdraw_time_value)
        + [withdraw_time_unit & 0xFF]
        + u16_be(repeat_count)
        + u16_be(interval_value)
    )


def parse_rsp_run_params(pdu: List[int]) -> Dict[str, Any]:
    if len(pdu) != 19 or pdu[:3] != CMD_RSP:
        raise ValueError("invalid RSP payload")
    return {
        "cmd": "RSP",
        "channel": pdu[3],
        "mode": pdu[4],
        "syringe_code": pdu[5],
        "volume_value": (pdu[6] << 8) | pdu[7],
        "volume_unit": pdu[8],
        "infuse_time_value": (pdu[9] << 8) | pdu[10],
        "infuse_time_unit": pdu[11],
        "withdraw_time_value": (pdu[12] << 8) | pdu[13],
        "withdraw_time_unit": pdu[14],
        "repeat_count": (pdu[15] << 8) | pdu[16],
        "interval_value": (pdu[17] << 8) | pdu[18],
    }


def parse_rss_system_state(pdu: List[int]) -> Dict[str, Any]:
    if len(pdu) != 17 or pdu[:3] != CMD_RSS:
        raise ValueError("invalid RSS payload")
    return {
        "cmd": "RSS",
        "enable_mask": pdu[3],
        "copy_mask": pdu[4],
        "delay_values": [
            (pdu[5] << 8) | pdu[6],
            (pdu[7] << 8) | pdu[8],
            (pdu[9] << 8) | pdu[10],
            (pdu[11] << 8) | pdu[12],
        ],
        "delay_units": [pdu[13], pdu[14], pdu[15], pdu[16]],
    }


def parse_rse_run_state(pdu: List[int]) -> Dict[str, Any]:
    if len(pdu) != 5 or pdu[:3] != CMD_RSE:
        raise ValueError("invalid RSE payload")
    sys_state = pdu[3]
    q_state = pdu[4]
    return {
        "cmd": "RSE",
        "sys_runstate": sys_state,
        "q_runstate": q_state,
        "all_run": bool(sys_state & 0x01),
        "ch1_run": bool(sys_state & 0x02),
        "ch2_run": bool(sys_state & 0x04),
        "ch3_run": bool(sys_state & 0x08),
        "ch4_run": bool(sys_state & 0x10),
    }


def parse_ack(pdu: List[int]) -> Dict[str, Any]:
    if pdu == CMD_WSP:
        return {"cmd": "WSP", "ack": True}
    if pdu == CMD_WSS:
        return {"cmd": "WSS", "ack": True}
    if pdu == CMD_W:
        return {"cmd": "W", "ack": True}
    if pdu == CMD_WSE:
        return {"cmd": "WSE", "ack": True}
    return {"cmd": "UNKNOWN", "ack": False, "pdu": pdu}


def parse_pdu_auto(pdu: List[int]) -> Dict[str, Any]:
    if len(pdu) >= 3 and pdu[:3] == CMD_RSP and len(pdu) == 19:
        return parse_rsp_run_params(pdu)
    if len(pdu) >= 3 and pdu[:3] == CMD_RSS and len(pdu) == 17:
        return parse_rss_system_state(pdu)
    if len(pdu) >= 3 and pdu[:3] == CMD_RSE and len(pdu) == 5:
        return parse_rse_run_state(pdu)
    return parse_ack(pdu)


class TSPumpProtocolClient:
    """TS protocol client that only depends on abstract transport."""

    def __init__(self, transport: Transport, debug: bool = False) -> None:
        self.transport = transport
        self.debug = bool(debug)

    def open(self) -> None:
        self.transport.open()

    def close(self) -> None:
        self.transport.close()

    def is_open(self) -> bool:
        return self.transport.is_open()

    def _log(self, text: str) -> None:
        if self.debug:
            print(text)

    @staticmethod
    def _hex(data: bytes | List[int]) -> str:
        return " ".join(f"{b:02X}" for b in data)

    def _read_one_frame(self, timeout: float = 1.0) -> bytes:
        start = time.monotonic()
        while True:
            if time.monotonic() - start > timeout:
                return b""
            b = self.transport.read(1, timeout=timeout)
            if not b:
                continue
            if b[0] == FLAG:
                break

        raw_body = bytearray()
        decoded = bytearray()
        esc_pending = False
        expected_len = None
        while True:
            if time.monotonic() - start > timeout:
                return b""
            b = self.transport.read(1, timeout=timeout)
            if not b:
                continue
            v = b[0]
            raw_body.append(v)

            if esc_pending:
                if v == 0x00:
                    decoded.append(ESC)
                elif v == 0x01:
                    decoded.append(FLAG)
                else:
                    # Keep tolerant here; parse_frame() will validate further.
                    decoded.append(v)
                esc_pending = False
            else:
                if v == ESC:
                    esc_pending = True
                else:
                    decoded.append(v)

            if len(decoded) >= 2 and expected_len is None:
                expected_len = int(decoded[1]) + 3
            if expected_len is not None and len(decoded) >= expected_len:
                break

        return bytes([FLAG]) + bytes(raw_body)

    def send_command(
        self,
        addr: int,
        pdu: List[int],
        wait_s: float = 0.2,
        timeout_s: float = 1.0,
    ) -> Dict[str, Any]:
        frame = build_frame(addr, pdu)
        self.transport.reset_buffers()
        self._log(f"TX: {self._hex(frame)}")
        self.transport.write(frame)
        time.sleep(max(0.0, float(wait_s)))

        raw = self._read_one_frame(timeout=float(timeout_s))
        self._log(f"RX: {self._hex(raw) if raw else '(empty)'}")
        if not raw:
            return {"raw": b"", "frame": None, "parsed": None}

        frame_decoded = parse_frame(raw)
        parsed = parse_pdu_auto(frame_decoded["pdu"])
        return {
            "raw": raw,
            "frame": frame_decoded,
            "parsed": parsed,
        }

    def read_run_state(self, addr: int = 1) -> Dict[str, Any]:
        return self.send_command(addr=addr, pdu=pdu_read_run_state())

    def set_run_state(
        self,
        addr: int = 1,
        sys_runstate: int = 0,
        q_runstate: int = 0,
        cmd_variant: str = "W",
    ) -> Dict[str, Any]:
        return self.send_command(
            addr=addr,
            pdu=pdu_set_run_state(sys_runstate=sys_runstate, q_runstate=q_runstate, cmd_variant=cmd_variant),
        )

    def read_system_state(self, addr: int = 1) -> Dict[str, Any]:
        return self.send_command(addr=addr, pdu=pdu_read_system_state())

    def set_system_state(
        self,
        addr: int = 1,
        enable_mask: int = 0x01,
        copy_mask: int = 0x00,
        delay_values: Optional[List[int]] = None,
        delay_units: Optional[List[int]] = None,
    ) -> Dict[str, Any]:
        if delay_values is None:
            delay_values = [1, 1, 1, 1]
        if delay_units is None:
            delay_units = [0, 0, 0, 0]
        return self.send_command(
            addr=addr,
            pdu=pdu_set_system_state(
                enable_mask=enable_mask,
                copy_mask=copy_mask,
                delay_values=delay_values,
                delay_units=delay_units,
            ),
        )

    def read_run_params(self, addr: int = 1, channel: int = 1) -> Dict[str, Any]:
        return self.send_command(addr=addr, pdu=pdu_read_run_params(channel=channel))

    def set_run_params(
        self,
        addr: int = 1,
        channel: int = 1,
        mode: int = 1,
        syringe_code: int = 0x18,
        volume_value: int = 1000,
        volume_unit: int = 4,
        infuse_time_value: int = 100,
        infuse_time_unit: int = 2,
        withdraw_time_value: int = 100,
        withdraw_time_unit: int = 2,
        repeat_count: int = 1,
        interval_value: int = 0,
    ) -> Dict[str, Any]:
        return self.send_command(
            addr=addr,
            pdu=pdu_set_run_params(
                channel=channel,
                mode=mode,
                syringe_code=syringe_code,
                volume_value=volume_value,
                volume_unit=volume_unit,
                infuse_time_value=infuse_time_value,
                infuse_time_unit=infuse_time_unit,
                withdraw_time_value=withdraw_time_value,
                withdraw_time_unit=withdraw_time_unit,
                repeat_count=repeat_count,
                interval_value=interval_value,
            ),
        )
