import time
from typing import Callable, Optional

import serial


class SerialLink:
    """Small reconnecting newline serial helper."""

    def __init__(
        self,
        port: str,
        baud_rate: int,
        read_timeout: float = 0.0,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.port = port
        self.baud_rate = baud_rate
        self.read_timeout = read_timeout
        self.on_log = on_log or (lambda _msg: None)
        self._serial: Optional[serial.Serial] = None
        self._last_open_attempt = 0.0

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def open(self) -> bool:
        now = time.monotonic()
        if now - self._last_open_attempt < 1.0:
            return self.is_open

        self._last_open_attempt = now

        if self.is_open:
            return True

        try:
            self.on_log(f"Opening serial port {self.port} at {self.baud_rate}")
            self._serial = serial.Serial(
                self.port,
                self.baud_rate,
                timeout=self.read_timeout,
                write_timeout=0.2,
            )

            # ESP32 often resets when serial opens. Give it a moment, then clear boot noise.
            time.sleep(1.5)
            self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()

            self.on_log("Serial port open")
            return True
        except serial.SerialException as exc:
            self.on_log(f"Serial open failed: {exc}")
            self._serial = None
            return False

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except serial.SerialException:
                pass
        self._serial = None

    def write_line(self, line: str) -> bool:
        if not self.open():
            return False

        assert self._serial is not None

        try:
            data = (line.rstrip("\r\n") + "\n").encode("utf-8")
            self._serial.write(data)
            self._serial.flush()
            return True
        except serial.SerialException as exc:
            self.on_log(f"Serial write failed: {exc}")
            self.close()
            return False

    def read_available_lines(self, max_lines: int = 20) -> list[str]:
        if not self.is_open:
            return []

        assert self._serial is not None
        lines: list[str] = []

        for _ in range(max_lines):
            try:
                waiting = self._serial.in_waiting
                if waiting <= 0:
                    break

                raw = self._serial.readline()
                if not raw:
                    break

                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    lines.append(text)
            except serial.SerialException as exc:
                self.on_log(f"Serial read failed: {exc}")
                self.close()
                break

        return lines
