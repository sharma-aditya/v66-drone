#!/usr/bin/env python3
"""Bench test step 1 (props OFF or drone held down).

Sends the WiFi UAV app's handshake packets while the bridge is DISARMED and reports
whether the drone replies. Nothing here arms the drone or sends takeoff.
Packet constants are from TurboDrone (Apache-2.0).
"""
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from v66 import Bridge  # noqa: E402

START_STREAM = bytes.fromhex("ef000400")
REQUEST_A = bytes.fromhex(
    "ef025800020200010000000005000000140066148080808000020000000000000000000002990000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00324b142d0000")
REQUEST_B = bytes.fromhex(
    "ef027c00020200010200000009000000140066148080808000020000000000000000000002990000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00324b142d000008000000000000000100000014000000ffffffff09000000000000000300000010000000")


def main() -> None:
    b = Bridge()
    print("waiting for the bridge to join the drone hotspot...")
    t = time.time()
    while time.time() - t < 20 and not b.status()["drone_wifi"]:
        time.sleep(0.5)
    s = b.status()
    print("linked:", s["drone_wifi"], s["drone_ssid"], "armed:", s["armed"])
    if not s["drone_wifi"]:
        return
    for port in (8800, 8801):
        for name, pk in (("START", START_STREAM), ("REQ_A", REQUEST_A), ("REQ_B", REQUEST_B)):
            print(port, name, b.cmd(f"rawudp {port} {pk.hex()}", timeout=4))
        time.sleep(1.5)
        s = b.status()
        print(f"after port {port}: rx_packets={s['rx_packets']} rx_bytes={s['rx_bytes']} head={s['rx_head']}")
    b.ser.close()


if __name__ == "__main__":
    main()
