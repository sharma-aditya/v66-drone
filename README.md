# V66 drone, controlled by Claude

```
Claude ──MCP──> host/mcp_server.py ──USB serial──> XIAO ESP32-S3 (firmware/drone_bridge)
                                                       │ joins the drone's open hotspot FLOW_xxxxx
                                                       ▼
                                             V66 drone 192.168.169.1 UDP 8800
```

The drone is its own Wi-Fi hotspot (phone app: **WiFi UAV**, `com.lcfld.fldpublic`).
If the Mac joined that hotspot it would drop off the home network, so the ESP32 joins
the drone and the Mac talks to the ESP32 over USB.

Protocol, as captured from the WiFi UAV app on 2026-12-02 (`captures/app_session_1.txt`,
sniffed by the ESP32 in promiscuous mode) and building on
[TurboDrone](https://github.com/marshallrichards/turbodrone) (Apache-2.0):

- Client sends `ef 00 04 00` to 192.168.169.1:8800 (every 200 ms) until the drone answers.
  **Do not send control packets before that**: the drone then holds the session but never replies.
- The drone streams video fragments (`93 01 ...`, 1080 bytes) from port 1234 to the client's source port.
  Frame sequence is bytes 8..15.
- Client sends native ACK packets carrying the RC command:
  `ef 02 <len16> 02 02 00 01 | nslots 00 00 00 | cmd_seq32 | 14 00 | cmd[64] | 32 4b 14 2d 00 | 00 | slots`
  with cmd = `66 14 <roll> <pitch> <throttle> <yaw> <flags> 02 00*10 <xor> 99`, centre 0x80.
  Flags: 0x01 takeoff/land, 0x02 emergency stop, 0x04 gyro calibrate.
- Only one controller at a time: close the phone app before using the bridge.

Bench-tested 2026-12-02 (props off): arm, takeoff (motors spun), kill (motors stopped).

## Safety

- Boots **disarmed**; only centred sticks with no flags are sent until `arm`.
- Deadman: sticks centre if the host goes quiet for 600 ms.
- Host silent for 3 s while armed → automatic land, then disarm.
- The MCP server keeps a 20 s heartbeat lease after each flight command. If Claude stops
  commanding, the lease lapses and the drone lands by itself.
- `kill` sends the emergency-stop flag: motors cut immediately and the drone drops.

## Flash

```bash
arduino-cli compile -b esp32:esp32:XIAO_ESP32S3 firmware/drone_bridge
arduino-cli upload -b esp32:esp32:XIAO_ESP32S3 -p /dev/cu.usbmodem1101 firmware/drone_bridge
```

The original "xiao_relay v6" firmware is saved in `backup/` (gitignored). Restore with
`esptool --port <port> write-flash 0 backup/xiao_relay_v6_full_flash.bin`.

## Use

```bash
python3 host/v66.py status
claude mcp add v66-drone -- python3 /Users/adityasharma/Sandbox/v66-drone/host/mcp_server.py
```

Tools: `drone_status`, `drone_arm`, `drone_disarm`, `drone_takeoff`, `drone_land`,
`drone_kill`, `drone_move`, `drone_speed`.

Stick directions (sign of pitch/roll/yaw) are not yet confirmed in flight.

Only one program can hold the USB port. Opening it resets the ESP32 (about 10 s to
rejoin the drone), so never start a second client while flying.

`firmware/wifi_scan` is a helper that joins home Wi-Fi (credentials from `network.json`
via `firmware/gen_secrets.py`, never committed) and lists nearby networks.
