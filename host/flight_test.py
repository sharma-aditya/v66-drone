#!/usr/bin/env python3
"""Supervised flight tests. Each test is self-contained and ends on the ground, because
opening the USB port resets the ESP32 (so a flight can't span two runs).

    python3 host/flight_test.py hover            # takeoff, hover 4 s, land
    python3 host/flight_test.py nudge pitch 40   # takeoff, 1 s nudge, land
"""
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from v66 import Bridge  # noqa: E402


def hold(b: Bridge, seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        b.cmd("ping")
        time.sleep(0.2)


def main() -> None:
    test = sys.argv[1] if len(sys.argv) > 1 else "hover"
    b = Bridge()
    try:
        t = time.time()
        while time.time() - t < 30:
            try:
                if b.status()["drone_session"]:
                    break
            except TimeoutError:
                pass
            time.sleep(0.5)
        else:
            print("drone session never came up; is the phone app closed?")
            return
        b.renew_lease(60)
        print(b.cmd("speed 0"))
        print(b.cmd("arm"))
        print(b.cmd("takeoff"))
        hold(b, 5.0)  # climb to hover height
        if test == "nudge":
            axis, amount = sys.argv[2], int(sys.argv[3])
            v = {"yaw": 0, "pitch": 0, "throttle": 0, "roll": 0}
            v[axis] = max(-80, min(80, amount))
            dur = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
            print("nudge", v, b.move(v["yaw"], v["pitch"], v["throttle"], v["roll"], min(dur, 3.0)))
            hold(b, 2.0)
        else:
            hold(b, 4.0)
        print(b.cmd("land"))
        hold(b, 5.0)
    except KeyboardInterrupt:
        print(b.cmd("kill"))
    except Exception as e:
        print("error, landing:", e)
        try:
            b.cmd("land")
            hold(b, 4.0)
        except Exception:
            pass
    finally:
        b.lease_until = 0
        try:
            print(b.cmd("disarm"))
        except Exception:
            pass
        for e in b.drain_events():
            print(e)


if __name__ == "__main__":
    main()
