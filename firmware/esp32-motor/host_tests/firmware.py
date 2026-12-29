"""Builds src/main.cpp for this PC and runs it as a simulated board.

Needs g++. Set FIRMWARE_SOURCE to test another version of main.cpp.
"""

import ctypes
import itertools
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = Path(os.environ.get("FIRMWARE_SOURCE", HERE.parent / "src/main.cpp")).resolve()
FLAGS = ["-std=c++17", "-Wall", "-Wextra", "-I", str(HERE / "stubs"),
         f'-DFIRMWARE_SOURCE="{SOURCE}"']
_temp = tempfile.TemporaryDirectory(prefix="sparx-firmware-")
_built = {}
_copies = itertools.count()


def build(source, *flags):
    if source not in _built:
        output = Path(_temp.name) / Path(source).stem
        subprocess.run([os.environ.get("CXX", "g++"), *FLAGS, *flags,
                        str(HERE / source), "-o", str(output)], check=True)
        _built[source] = output
    return _built[source]


class Board:
    """One ESP32. Time moves only when a method moves it, and continues across resets."""

    def __init__(self, start_ms=0):
        self.library = build("board_api.cpp", "-O2", "-shared", "-fPIC")
        self.start_ms = start_ms
        self.offset = 0.0
        self.lib = None
        self.pins = 0, 0
        self.boot()

    def boot(self, reason=1):
        """Reset the board. 1 is power-on or the reset line, 6 the task watchdog."""
        if self.lib:
            self.offset = self.now
        saved = self.lib.board_saved() if self.lib else -1
        self.partial = b""
        # A new copy gives new firmware variables. It stays on disk, because the
        # loader reuses a loaded library if a file gets the same name or inode.
        copy = Path(_temp.name) / f"board-{next(_copies)}.so"
        shutil.copy(self.library, copy)
        lib = ctypes.CDLL(str(copy))
        lib.board_boot.argtypes = [ctypes.c_uint32, ctypes.c_int]
        lib.board_run.argtypes = [ctypes.c_uint64]
        lib.board_send.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.board_receive.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.board_receive.restype = lib.board_waiting.restype = ctypes.c_size_t
        lib.board_now_us.restype = ctypes.c_uint64
        lib.board_moving_writes.restype = lib.board_analog_reads.restype = ctypes.c_ulong
        lib.board_save(saved, 0)
        self.lib = lib
        self.volts(*self.pins)
        if not lib.board_boot(self.start_ms, reason):
            raise AssertionError("Watchdog reset during setup")

    @property
    def now(self):
        """Seconds since the simulation began."""
        return self.offset + self.lib.board_now_us() / 1e6

    @property
    def pulses(self):
        return self.lib.board_pulse(18), self.lib.board_pulse(19)

    @property
    def moving_writes(self):
        """How many times this boot has written a pulse other than neutral."""
        return self.lib.board_moving_writes()

    def run(self, seconds):
        """Run the firmware. Returns False if the watchdog reset the board."""
        if self.lib.board_run(round(seconds * 1e6)):
            return True
        self.boot(reason=6)
        return False

    def volts(self, gpio34, gpio35):
        """Set the mV at the two divider pins."""
        self.pins = gpio34, gpio35
        self.lib.board_volts(34, gpio34)
        self.lib.board_volts(35, gpio35)

    def hang(self):
        """Make the next pass of loop() get stuck."""
        self.lib.board_hang()

    def send(self, data):
        self.lib.board_send(data, len(data))

    def waiting(self):
        return self.lib.board_waiting()

    def receive(self, size=1 << 16):
        buffer = ctypes.create_string_buffer(size)
        count = self.lib.board_receive(buffer, size)
        return buffer.raw[:count]

    def lines(self):
        """Complete lines received since the last call."""
        *lines, self.partial = (self.partial + self.receive()).split(b"\n")
        return [line.decode().strip() for line in lines]

    def ask(self, *lines, wait=0.05):
        """Send lines and return the replies, without telemetry."""
        self.lines()
        self.send("".join(line + "\n" for line in lines).encode("latin-1"))
        self.run(wait)
        return [line for line in self.lines() if not line.startswith("TEL ")]

    def status(self):
        fields = next(line for line in self.ask("STATUS") if line.startswith("STATUS ")).split()
        return dict(armed=fields[2] == "1", failsafe=fields[3] == "1",
                    output=(int(fields[4]), int(fields[5])), age=int(fields[8]))
