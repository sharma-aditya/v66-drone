#!/usr/bin/env python3
"""Minimal MCP (stdio) server that lets Claude fly the V66 through the ESP32 bridge.

No dependencies beyond pyserial. Register it with Claude Code:
    claude mcp add v66-drone -- python3 /Users/adityasharma/Sandbox/v66-drone/host/mcp_server.py

Safety: the drone starts disarmed. Every flight tool renews a 20 s heartbeat lease;
if Claude issues no drone commands for 20 s the heartbeat stops and the firmware
auto-lands 3 s later. drone_kill cuts the motors immediately.
"""
from __future__ import annotations

import json
import sys
import traceback

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from v66 import Bridge  # noqa: E402

_bridge: Bridge | None = None


def bridge() -> Bridge:
    global _bridge
    if _bridge is None:
        _bridge = Bridge()
    return _bridge


def _axis(desc: str) -> dict:
    return {"type": "integer", "minimum": -100, "maximum": 100, "description": desc}


TOOLS = [
    {"name": "drone_status", "description": "Bridge and drone link status: Wi-Fi link, armed, sticks, recent events.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_arm", "description": "Arm the bridge so takeoff and movement are accepted. Only after the human confirms the area is clear.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_disarm", "description": "Disarm: centre sticks and ignore movement commands (does not land).",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_takeoff", "description": "One-key takeoff (drone must be armed and on the ground).",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_land", "description": "One-key land. The gentle way to end a flight.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_kill", "description": "EMERGENCY STOP: cuts motors immediately (the drone drops), then disarms.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "drone_move",
     "description": "Hold stick positions for up to 3 s, then centre them (drone then holds position). "
                    "pitch>0 forward, roll>0 right, yaw>0 rotate clockwise, throttle>0 climb.",
     "inputSchema": {"type": "object", "properties": {
         "yaw": _axis("rotate"), "pitch": _axis("forward/back"), "throttle": _axis("up/down"),
         "roll": _axis("left/right"),
         "duration_s": {"type": "number", "minimum": 0, "maximum": 3}},
         "required": ["duration_s"]}},
    {"name": "drone_speed", "description": "Stick authority: 0 = 30% (default), 1 = 60%, 2 = 100%.",
     "inputSchema": {"type": "object", "properties": {"level": {"type": "integer", "minimum": 0, "maximum": 2}},
                     "required": ["level"]}},
]


def call_tool(name: str, a: dict) -> str:
    b = bridge()
    if name == "drone_status":
        return json.dumps({"status": b.status(), "events": b.drain_events()}, indent=2)
    if name == "drone_kill":
        b.lease_until = 0
        return b.cmd("kill")
    if name == "drone_disarm":
        b.lease_until = 0
        return b.cmd("disarm")
    if name == "drone_speed":
        return b.cmd(f"speed {int(a['level'])}")
    # flight commands renew the heartbeat lease
    b.renew_lease()
    if name == "drone_arm":
        return b.cmd("arm")
    if name == "drone_takeoff":
        return b.cmd("takeoff")
    if name == "drone_land":
        return b.cmd("land")
    if name == "drone_move":
        r = b.move(int(a.get("yaw", 0)), int(a.get("pitch", 0)), int(a.get("throttle", 0)),
                   int(a.get("roll", 0)), float(a["duration_s"]))
        b.renew_lease()
        return r
    raise ValueError(f"unknown tool {name}")


def reply(id_, result=None, error=None):
    msg = {"jsonrpc": "2.0", "id": id_}
    if error is not None:
        msg["error"] = error
    else:
        msg["result"] = result
    sys.stdout.write(json.dumps(msg) + "\n")
    sys.stdout.flush()


def main() -> None:
    for raw in sys.stdin:
        raw = raw.strip()
        if not raw:
            continue
        try:
            req = json.loads(raw)
        except json.JSONDecodeError:
            continue
        method, id_ = req.get("method"), req.get("id")
        if id_ is None:
            continue  # notification
        if method == "initialize":
            reply(id_, {"protocolVersion": req.get("params", {}).get("protocolVersion", "2025-06-18"),
                        "capabilities": {"tools": {}},
                        "serverInfo": {"name": "v66-drone", "version": "1"}})
        elif method == "tools/list":
            reply(id_, {"tools": TOOLS})
        elif method == "tools/call":
            p = req.get("params", {})
            try:
                text = call_tool(p.get("name"), p.get("arguments") or {})
                reply(id_, {"content": [{"type": "text", "text": text}], "isError": text.startswith("ERR")})
            except Exception as e:  # report, don't crash the server
                reply(id_, {"content": [{"type": "text", "text": f"ERR {e}\n{traceback.format_exc(limit=2)}"}],
                            "isError": True})
        elif method == "ping":
            reply(id_, {})
        else:
            reply(id_, error={"code": -32601, "message": f"unknown method {method}"})


if __name__ == "__main__":
    try:
        main()
    finally:
        if _bridge:
            _bridge.close()
