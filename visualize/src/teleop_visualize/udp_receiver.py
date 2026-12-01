"""Ultra-low-latency non-blocking UDP JSON telemetry receiver."""

from __future__ import annotations

from dataclasses import dataclass
import json
import selectors
import socket
import time


_SO_BUSY_POLL = 46  # Linux asm-generic/socket.h SO_BUSY_POLL


@dataclass(frozen=True)
class TelemetryPacket:
    seq: int
    stamp_ns: int
    hand_config: str
    vision_ms: float
    retarget_ms: float
    joint_names: tuple[str, ...]
    qpos: tuple[float, ...]
    rx_monotonic_s: float


class UdpTelemetryReceiver:
    """Non-blocking UDP receiver that drains queued packets and keeps only the latest."""

    def __init__(self, host: str = "0.0.0.0", port: int = 9870, rcvbuf_bytes: int = 32768) -> None:
        self.host = host
        self.port = port
        self._rcvbuf_bytes = rcvbuf_bytes
        self._sock: socket.socket | None = None
        self._selector: selectors.BaseSelector | None = None
        self.rx_total = 0
        self.dropped_stale = 0
        self.parse_errors = 0

    def __enter__(self) -> UdpTelemetryReceiver:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self._rcvbuf_bytes)
        except OSError:
            pass
        try:
            sock.setsockopt(socket.SOL_SOCKET, _SO_BUSY_POLL, 50)
        except OSError:
            pass
        sock.bind((self.host, self.port))
        sock.setblocking(False)
        sel = selectors.DefaultSelector()
        sel.register(sock, selectors.EVENT_READ)
        self._sock = sock
        self._selector = sel
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._selector is not None:
            self._selector.close()
            self._selector = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def drain_latest(self, wait_timeout_s: float = 0.0) -> TelemetryPacket | None:
        """Return the newest UDP telemetry packet, discarding any older queued packets."""
        if self._sock is None or self._selector is None:
            raise RuntimeError("UdpTelemetryReceiver must be used inside a 'with' block")

        latest_raw: bytes | None = None
        drained = 0
        while True:
            try:
                data, _ = self._sock.recvfrom(65535)
                latest_raw = data
                drained += 1
            except BlockingIOError:
                break

        if latest_raw is None and wait_timeout_s > 0.0:
            events = self._selector.select(timeout=wait_timeout_s)
            if events:
                while True:
                    try:
                        data, _ = self._sock.recvfrom(65535)
                        latest_raw = data
                        drained += 1
                    except BlockingIOError:
                        break

        if latest_raw is None:
            return None

        self.rx_total += drained
        if drained > 1:
            self.dropped_stale += drained - 1

        try:
            obj = json.loads(latest_raw.decode("utf-8"))
            return TelemetryPacket(
                seq=int(obj.get("seq", 0)),
                stamp_ns=int(obj.get("stamp_ns", 0)),
                hand_config=str(obj.get("hand_config", "")),
                vision_ms=float(obj.get("vision_ms", 0.0)),
                retarget_ms=float(obj.get("retarget_ms", 0.0)),
                joint_names=tuple(str(n) for n in obj.get("joint_names", ())),
                qpos=tuple(float(v) for v in obj.get("qpos", ())),
                rx_monotonic_s=time.monotonic(),
            )
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
            self.parse_errors += 1
            return None
