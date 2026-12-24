#!/usr/bin/env python3
"""Capture the phone app's UDP traffic with the drone (the hotspot is open, so the
ESP32 can overhear it in promiscuous mode). The bridge sends nothing while sniffing.

    python3 host/sniff.py 90 captures/app_session.txt
"""
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from v66 import Bridge  # noqa: E402


def main() -> None:
    secs = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    out = sys.argv[2] if len(sys.argv) > 2 else "captures/sniff.txt"
    b = Bridge()
    t = time.time()
    while time.time() - t < 25 and not b.status()["drone_wifi"]:
        time.sleep(0.5)
    print(b.cmd(f"sniff {secs}"))
    end = time.time() + secs + 3
    n = 0
    with open(out, "w") as f:
        while time.time() < end:
            for e in b.drain_events():
                f.write(e + "\n")
                if e.startswith("SNF"):
                    n += 1
                else:
                    print(e)
            time.sleep(0.1)
    print(f"{n} UDP packets written to {out}")
    b.ser.close()


if __name__ == "__main__":
    main()
