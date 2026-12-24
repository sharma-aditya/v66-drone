#!/usr/bin/env python3
"""Talk to the drone_bridge firmware on the XIAO ESP32-S3 over USB serial.

Usage as a CLI:
    python3 host/v66.py status
    python3 host/v66.py raw "arm"          # send any firmware command
    python3 host/v66.py monitor            # print what the bridge says

The class `Bridge` is used by mcp_server.py. It owns the serial port and runs a
heartbeat "lease": while armed it pings the bridge until the lease expires. If nobody
renews the lease (Claude stops issuing commands), pings stop and the firmware lands
the drone by itself after 3 s.
"""
from __future__ import annotations

import glob
import json
import sys
import threading
import time

import serial  # pyserial

BAUD = 115200
DEFAULT_LEASE_S = 20.0


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        raise RuntimeError("ESP32 not found on USB (no /dev/cu.usbmodem*). Check the cable.")
    return ports[0]


class Bridge:
    def __init__(self, port: str | None = None, lease_s: float = DEFAULT_LEASE_S):
        self.port = port or find_port()
        # Open without toggling DTR/RTS so connecting doesn't reset the ESP32 mid-flight.
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = self.port, BAUD, 0.05
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        # Opening the port resets the ESP32-S3 (native USB). Wait for its boot banner so
        # the first command isn't lost while it restarts.
        deadline = time.time() + 4.0
        while time.time() < deadline:
            line = self._readline(deadline)
            if line and line.startswith("EVT boot"):
                break
        self.lock = threading.Lock()
        self.events: list[str] = []
        self.lease_s = lease_s
        self.lease_until = 0.0
        self._stop = False
        self._hb = threading.Thread(target=self._heartbeat, daemon=True)
        self._hb.start()

    # -- low level -----------------------------------------------------------
    def _readline(self, deadline: float) -> str | None:
        buf = b""
        while time.time() < deadline:
            chunk = self.ser.readline()
            if chunk:
                buf += chunk
                if buf.endswith(b"\n"):
                    return buf.decode(errors="replace").strip()
        return None

    def cmd(self, line: str, timeout: float = 2.0) -> str:
        """Send one command and return the matching OK/ERR line."""
        with self.lock:
            data = (line.strip() + "\n").encode()
            # small chunks: the ESP32's USB receive buffer overflows on long lines
            for i in range(0, len(data), 64):
                self.ser.write(data[i:i + 64])
                self.ser.flush()
                time.sleep(0.005)
            deadline = time.time() + timeout
            while True:
                resp = self._readline(deadline)
                if resp is None:
                    raise TimeoutError(f"no reply to {line!r}")
                if resp.startswith(("OK", "ERR")):
                    return resp
                if resp:
                    self.events.append(resp)
                    del self.events[:-50]

    def drain_events(self) -> list[str]:
        with self.lock:
            while self.ser.in_waiting:
                line = self._readline(time.time() + 0.1)
                if line:
                    self.events.append(line)
        out, self.events = self.events, []
        return out

    def renew_lease(self, seconds: float | None = None) -> None:
        self.lease_until = time.time() + (seconds if seconds is not None else self.lease_s)

    def _heartbeat(self) -> None:
        while not self._stop:
            if time.time() < self.lease_until:
                try:
                    self.cmd("ping", timeout=0.5)
                except Exception:
                    pass
            time.sleep(0.2)

    # -- high level ----------------------------------------------------------
    def status(self, timeout: float = 12.0) -> dict:
        # the firmware can be busy for several seconds while scanning/joining Wi-Fi
        for attempt in range(3):
            resp = self.cmd("status", timeout=timeout)
            if not resp.startswith("OK "):
                raise RuntimeError(resp)
            try:
                return json.loads(resp[3:])
            except json.JSONDecodeError:
                if attempt == 2:
                    raise  # a garbled line (USB hiccup); retry a couple of times

    def move(self, yaw: int, pitch: int, throttle: int, roll: int, duration_s: float) -> str:
        """Hold the given stick positions for duration_s, then centre them."""
        duration_s = max(0.0, min(3.0, duration_s))
        end = time.time() + duration_s
        resp = self.cmd(f"sticks {yaw} {pitch} {throttle} {roll}")
        if resp.startswith("ERR"):
            return resp
        while time.time() < end:
            time.sleep(min(0.2, max(0.0, end - time.time())))
            if time.time() < end:
                self.cmd(f"sticks {yaw} {pitch} {throttle} {roll}")
        self.cmd("sticks 0 0 0 0")
        return f"OK moved for {duration_s:.1f}s, sticks centred"

    def close(self) -> None:
        self._stop = True
        try:
            self.cmd("disarm", timeout=0.5)
        except Exception:
            pass
        self.ser.close()


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__)
        return 1
    b = Bridge()
    try:
        if argv[0] == "status":
            print(json.dumps(b.status(), indent=2))
        elif argv[0] == "raw":
            print(b.cmd(" ".join(argv[1:])))
        elif argv[0] == "monitor":
            while True:
                for e in b.drain_events():
                    print(e)
                time.sleep(0.2)
        else:
            print(f"unknown: {argv[0]}")
            return 1
    except KeyboardInterrupt:
        pass
    finally:
        b.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
