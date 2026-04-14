from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable, Dict

try:
    import serial
except Exception:
    serial = None


class Transport(ABC):
    """Communication transport abstraction, independent from pump protocols."""

    @abstractmethod
    def open(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def close(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def is_open(self) -> bool:
        raise NotImplementedError

    @abstractmethod
    def reset_buffers(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def write(self, data: bytes) -> int:
        raise NotImplementedError

    @abstractmethod
    def read(self, size: int, timeout: float | None = None) -> bytes:
        raise NotImplementedError


@dataclass
class SerialSettings:
    port: str
    baudrate: int = 1200
    timeout: float = 1.0
    parity: str = "E"


class SerialTransport(Transport):
    """
    Concrete transport using pyserial.
    Default config follows TS pump spec: 1200, 8E1.
    """

    def __init__(self, settings: SerialSettings) -> None:
        self.settings = settings
        self._ser = None

    def open(self) -> None:
        if self._ser is not None and self._ser.is_open:
            return
        if serial is None:
            raise RuntimeError("pyserial is required, install with: pip install pyserial")
        if not self.settings.port:
            raise ValueError("serial port is empty")

        parity = str(self.settings.parity).strip().upper()
        parity_map = {
            "E": serial.PARITY_EVEN,
            "N": serial.PARITY_NONE,
            "O": serial.PARITY_ODD,
        }
        if parity not in parity_map:
            raise ValueError(f"unsupported parity: {self.settings.parity}")

        self._ser = serial.Serial(
            port=self.settings.port,
            baudrate=int(self.settings.baudrate),
            bytesize=serial.EIGHTBITS,
            parity=parity_map[parity],
            stopbits=serial.STOPBITS_ONE,
            timeout=float(self.settings.timeout),
            write_timeout=float(self.settings.timeout),
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        try:
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
        except Exception:
            pass

    def close(self) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def reset_buffers(self) -> None:
        if self._ser is None:
            return
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()

    def write(self, data: bytes) -> int:
        if not self.is_open():
            raise RuntimeError("transport not open")
        return int(self._ser.write(data))

    def read(self, size: int, timeout: float | None = None) -> bytes:
        if not self.is_open():
            raise RuntimeError("transport not open")
        old_timeout = self._ser.timeout
        try:
            if timeout is not None:
                self._ser.timeout = float(timeout)
            return bytes(self._ser.read(int(size)))
        finally:
            self._ser.timeout = old_timeout


TransportBuilder = Callable[..., Transport]
_TRANSPORT_REGISTRY: Dict[str, TransportBuilder] = {}


def register_transport(name: str, builder: TransportBuilder) -> None:
    key = str(name).strip().lower()
    if not key:
        raise ValueError("transport name cannot be empty")
    _TRANSPORT_REGISTRY[key] = builder


def create_transport(name: str, **kwargs) -> Transport:
    key = str(name).strip().lower()
    builder = _TRANSPORT_REGISTRY.get(key)
    if builder is None:
        known = ", ".join(sorted(_TRANSPORT_REGISTRY.keys())) or "(none)"
        raise ValueError(f"unknown transport '{name}', available: {known}")
    return builder(**kwargs)


def _build_serial_transport(**kwargs) -> Transport:
    settings = SerialSettings(
        port=str(kwargs.get("port", "")),
        baudrate=int(kwargs.get("baudrate", 1200)),
        timeout=float(kwargs.get("timeout", 1.0)),
        parity=str(kwargs.get("parity", "E")),
    )
    return SerialTransport(settings=settings)


register_transport("serial", _build_serial_transport)
