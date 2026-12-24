// drone_bridge: XIAO ESP32-S3 joins the V66 drone's own Wi-Fi (FLOW_xxxxx) and turns
// simple text commands from the Mac (USB serial) into the WiFi UAV app's RC packets.
//
// Why a bridge: the drone is its own Wi-Fi hotspot. If the Mac joined it, the Mac would
// drop off the home network (and Claude with it). The ESP32 joins the drone instead and
// the Mac talks to the ESP32 over USB.
//
// Packet layout and constants follow TurboDrone's reverse-engineered WiFi UAV adapter
// (github.com/marshallrichards/turbodrone, Apache-2.0), which lists the V66 as tested.
//
// SAFETY MODEL
//  - Boots DISARMED. While disarmed only centred sticks with no flags are sent.
//  - "arm" is required before takeoff / land / sticks are accepted.
//  - Deadman: when armed, the host must send something (ping/sticks/...) at least every
//    DEADMAN_MS. If it goes quiet, sticks snap to centre (the drone holds position/height).
//  - Host silence for LINK_LOSS_MS while armed → automatic LAND, then disarm.
//  - "kill" sends the app's emergency-stop flag (motors cut immediately, the drone will
//    fall) for KILL_MS, then disarms. "land" is the gentle option.
//  - Losing the drone's Wi-Fi disarms.
//
// SERIAL COMMANDS (115200, one per line), replies are single lines starting with
// "OK", "ERR" or "EVT":
//   status | ping | arm | disarm | takeoff | land | kill | calibrate
//   sticks <yaw> <pitch> <throttle> <roll>   each -100..100, 0 = centre
//   speed <0|1|2>       (30% / 60% / 100% stick authority, default 0 = gentle)
//   video_start         (sends the start-stream packet; only if control needs it)
//   ssid <prefix>       (default FLOW_)

#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"

// ---- sniffer (debug): capture phone<->drone UDP on the open drone hotspot ----
struct SniffRec { uint8_t src[4], dst[4]; uint16_t sport, dport, len; uint8_t head[64]; uint8_t headLen; };
static const int SNIFF_Q = 32;
static SniffRec sniffQ[SNIFF_Q];
static volatile int sniffW = 0, sniffR = 0;
static volatile uint32_t sniffDropped = 0, sniffSeen = 0;
static uint32_t sniffUntil = 0;

static void IRAM_ATTR sniffCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t *pk = (const wifi_promiscuous_pkt_t *)buf;
  const uint8_t *f = pk->payload; int n = pk->rx_ctrl.sig_len;
  if (n < 24 + 8 + 20 + 8) return;
  uint8_t fc0 = f[0];
  int hdr = 24; if ((fc0 & 0xF0) == 0x80) hdr += 2;          // QoS data
  if (f[1] & 0x40) return;                                   // protected: can't read
  const uint8_t *llc = f + hdr;
  if (!(llc[0] == 0xAA && llc[1] == 0xAA && llc[6] == 0x08 && llc[7] == 0x00)) return;  // IPv4
  const uint8_t *ip = llc + 8; int ihl = (ip[0] & 0x0F) * 4;
  if (ip[9] != 17) return;                                   // UDP only
  const uint8_t *u = ip + ihl;
  if (u + 8 > f + n) return;
  sniffSeen++;
  int next = (sniffW + 1) % SNIFF_Q;
  if (next == sniffR) { sniffDropped++; return; }
  SniffRec &r = sniffQ[sniffW];
  memcpy(r.src, ip + 12, 4); memcpy(r.dst, ip + 16, 4);
  r.sport = (u[0] << 8) | u[1]; r.dport = (u[2] << 8) | u[3]; r.len = ((u[4] << 8) | u[5]) - 8;
  int avail = (f + n - 4) - (u + 8); if (avail < 0) avail = 0;  // minus FCS
  r.headLen = avail < 64 ? avail : 64; memcpy(r.head, u + 8, r.headLen);
  sniffW = next;
}

static const char *FW_VERSION = "drone_bridge 1";
static const IPAddress DRONE_IP(192, 168, 169, 1);
static const uint16_t DRONE_PORT = 8800;
static const uint32_t TX_PERIOD_MS = 20;      // 50 Hz, the app runs at ~20 Hz, TurboDrone 50-80 Hz
static const uint32_t DEADMAN_MS = 600;
static const uint32_t LINK_LOSS_MS = 3000;
static const uint32_t KILL_MS = 1000;
static const uint32_t FLAG_HOLD_PACKETS = 1;  // one-shot flags go out in exactly one packet

static const uint8_t FLAG_TAKEOFF_OR_LAND = 0x01;
static const uint8_t FLAG_STOP = 0x02;
static const uint8_t FLAG_CALIBRATION = 0x04;

static const float SPEED_SCALES[3] = {0.30f, 0.60f, 1.00f};

WiFiUDP udp;
String ssidPrefix = "FLOW_";
String droneSsid;
bool armed = false;
int8_t stickYaw = 0, stickPitch = 0, stickThr = 0, stickRoll = 0;  // -100..100
uint8_t speedIdx = 0;
uint8_t pendingFlags = 0;
uint32_t pendingFlagPackets = 0;
uint32_t lastHostMs = 0, lastSticksMs = 0, lastTxMs = 0, lastScanMs = 0;
uint32_t killUntilMs = 0;
bool autoLanded = false;
uint16_t ctr1 = 0, ctr2 = 1, ctr3 = 2;
uint32_t packetsSent = 0;
uint32_t lastDroneRxMs = 0, lastStartMs = 0;
uint32_t lastFrameSeq = 0, cmdSeq = 0;
bool frameSeen = false;
static const uint32_t SESSION_TIMEOUT_MS = 3000;
static bool droneTalking() { return lastDroneRxMs && millis() - lastDroneRxMs < SESSION_TIMEOUT_MS; }
uint32_t rxPackets = 0, rxBytes = 0;
uint8_t rxFirst[16]; int rxFirstLen = 0;
String rxFrom;
WiFiUDP udp2;  // ephemeral-port socket for debug probes
String lastIntent = "";
String lineBuf;
bool debugAlive = false;

static uint8_t axisByte(int8_t v, float scale) {
  float centred = (v / 100.0f) * 127.0f * scale;
  int b = (int)lroundf(128.0f + centred);
  return (uint8_t)constrain(b, 0, 255);
}

// Build one native ACK/request packet with the extended RC command embedded, laid out
// exactly like the WiFi UAV app's (see captures/app_session_1.txt):
//   ef 02 <len16> 02 02 00 01 | <nslots> 00 00 00 | <cmd_seq32> | <cmd_len16> | cmd[64]
//   | 32 4b 14 2d 00 | 00 | slots: <frame_seq64> <status32> <rec_len32>
// We ACK the newest video frame as complete so the drone keeps the session alive.
// Command: 66 14 <a0> <a1> <a2> <a3> <flags> <headless> 00*10 <xor> 99
static size_t buildPacket(uint8_t *p, uint8_t flags, bool sticksLive) {
  size_t n = 0;
  const uint8_t head[] = {0xef, 0x02, 0x00, 0x00, 0x02, 0x02, 0x00, 0x01};
  memcpy(p, head, sizeof head); n = sizeof head;
  bool haveFrame = frameSeen;
  p[n++] = haveFrame ? 1 : 0; p[n++] = 0; p[n++] = 0; p[n++] = 0;
  uint32_t cs = cmdSeq++;
  memcpy(p + n, &cs, 4); n += 4;
  p[n++] = 0x14; p[n++] = 0x00;  // command length 20

  float s = SPEED_SCALES[speedIdx];
  uint8_t ax[4];
  // axis order per TurboDrone fld path (tested on V66): roll, pitch, throttle, yaw
  ax[0] = sticksLive ? axisByte(stickRoll, s) : 128;
  ax[1] = sticksLive ? axisByte(stickPitch, s) : 128;
  ax[2] = sticksLive ? axisByte(stickThr, 1.0f) : 128;  // throttle is never speed-scaled in the app
  ax[3] = sticksLive ? axisByte(stickYaw, s) : 128;
  uint8_t *c = p + n;
  memset(c, 0, 64);
  c[0] = 0x66; c[1] = 0x14;
  uint8_t x = 0;
  for (int i = 0; i < 4; i++) { c[2 + i] = ax[i]; x ^= ax[i]; }
  c[6] = flags; x ^= flags;
  c[7] = 0x02; x ^= 0x02;  // headless off
  c[18] = x; c[19] = 0x99;
  n += 64;
  const uint8_t q[] = {0x32, 0x4b, 0x14, 0x2d, 0x00, 0x00};
  memcpy(p + n, q, sizeof q); n += sizeof q;
  if (haveFrame) {
    uint64_t fs = lastFrameSeq; memcpy(p + n, &fs, 8); n += 8;
    uint32_t st = 1, rl = 16; memcpy(p + n, &st, 4); n += 4; memcpy(p + n, &rl, 4); n += 4;
  }
  p[2] = n & 0xff; p[3] = n >> 8;
  return n;
}

static bool droneLinked() { return WiFi.status() == WL_CONNECTED; }

static void centreSticks() { stickYaw = stickPitch = stickThr = stickRoll = 0; }

static void disarm(const char *why) {
  if (armed) Serial.printf("EVT disarmed reason=%s\n", why);
  armed = false;
  centreSticks();
}

static void queueFlags(uint8_t f, const char *intent) {
  pendingFlags = f;
  pendingFlagPackets = FLAG_HOLD_PACKETS;
  lastIntent = intent;
}

static String rxHex() {
  String h; char b[3];
  for (int i = 0; i < rxFirstLen; i++) { snprintf(b, 3, "%02x", rxFirst[i]); h += b; }
  return h;
}

static void printStatus() {
  uint32_t now = millis();
  Serial.printf(
      "OK {\"fw\":\"%s\",\"drone_wifi\":%s,\"drone_ssid\":\"%s\",\"rssi\":%d,\"ip\":\"%s\","
      "\"armed\":%s,\"killing\":%s,\"speed\":%u,\"sticks\":[%d,%d,%d,%d],"
      "\"host_quiet_ms\":%lu,\"packets\":%lu,\"drone_session\":%s,\"rx_packets\":%lu,\"rx_bytes\":%lu,\"rx_head\":\"%s\",\"gw\":\"%s\",\"rx_from\":\"%s\",\"last_intent\":\"%s\"}\n",
      FW_VERSION, droneLinked() ? "true" : "false", droneSsid.c_str(), droneLinked() ? WiFi.RSSI() : 0,
      WiFi.localIP().toString().c_str(), armed ? "true" : "false", (killUntilMs > now) ? "true" : "false",
      speedIdx, stickYaw, stickPitch, stickThr, stickRoll, (unsigned long)(now - lastHostMs),
      (unsigned long)packetsSent, droneTalking() ? "true" : "false", (unsigned long)rxPackets, (unsigned long)rxBytes, rxHex().c_str(), WiFi.gatewayIP().toString().c_str(), rxFrom.c_str(), lastIntent.c_str());
}

static void handleLine(String line) {
  line.trim();
  if (!line.length()) return;
  lastHostMs = millis();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String args = sp < 0 ? "" : line.substring(sp + 1);
  cmd.toLowerCase();

  if (cmd == "ping") { Serial.println("OK pong"); return; }
  if (cmd == "status") { printStatus(); return; }
  if (cmd == "kill") {
    killUntilMs = millis() + KILL_MS;
    disarm("kill");
    lastIntent = "KILL";
    Serial.println("OK kill: emergency stop flag sending for 1s, disarmed");
    return;
  }
  if (cmd == "disarm") { disarm("host"); Serial.println("OK disarmed"); return; }
  if (cmd == "ssid") {
    if (!args.length()) { Serial.println("ERR usage: ssid <prefix>"); return; }
    ssidPrefix = args; disarm("ssid change"); WiFi.disconnect(); droneSsid = "";
    Serial.printf("OK ssid prefix=%s\n", ssidPrefix.c_str());
    return;
  }
  if (cmd == "speed") {
    int v = args.toInt();
    if (v < 0 || v > 2 || !args.length()) { Serial.println("ERR usage: speed <0|1|2>"); return; }
    speedIdx = v; Serial.printf("OK speed=%d\n", v); return;
  }
  if (cmd == "video_start") {
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    const uint8_t start[] = {0xef, 0x00, 0x04, 0x00};
    udp.beginPacket(DRONE_IP, DRONE_PORT); udp.write(start, sizeof start); udp.endPacket();
    Serial.println("OK video_start sent");
    return;
  }
  if (cmd == "sniff") {  // debug: sniff <seconds>; listen to other clients' UDP with the drone
    if (armed) { Serial.println("ERR disarm first"); return; }
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    int secs = constrain((int)args.toInt(), 1, 120);
    wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA};
    esp_wifi_set_promiscuous_filter(&flt);
    esp_wifi_set_promiscuous_rx_cb(sniffCb);
    esp_wifi_set_promiscuous(true);
    sniffUntil = millis() + secs * 1000UL;
    Serial.printf("OK sniffing %ds\n", secs);
    return;
  }
  if (cmd == "tcpprobe") {  // debug: tcpprobe <port>; does the drone accept TCP on that port?
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    WiFiClient c; uint32_t t0 = millis();
    bool ok = c.connect(DRONE_IP, args.toInt(), 1500);
    Serial.printf("OK tcpprobe %d %s in %lums\n", (int)args.toInt(), ok ? "open" : "closed/timeout", (unsigned long)(millis() - t0));
    c.stop();
    return;
  }
  if (cmd == "rawudp") {  // debug: rawudp <port> <hex>; refused while armed
    if (armed) { Serial.println("ERR disarm first"); return; }
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    int sp2 = args.indexOf(' ');
    if (sp2 < 0) { Serial.println("ERR usage: rawudp <port> <hex>"); return; }
    int port = args.substring(0, sp2).toInt();
    String hex = args.substring(sp2 + 1); hex.trim();
    uint8_t buf[200]; size_t n = 0;
    for (size_t i = 0; i + 1 < hex.length() && n < sizeof buf; i += 2)
      buf[n++] = (uint8_t)strtol(hex.substring(i, i + 2).c_str(), nullptr, 16);
    udp2.beginPacket(DRONE_IP, port); udp2.write(buf, n); udp2.endPacket();
    Serial.printf("OK rawudp %u bytes to %d\n", (unsigned)n, port);
    return;
  }
  if (cmd == "calibrate") {
    if (armed) { Serial.println("ERR disarm first; calibrate only on the ground"); return; }
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    queueFlags(FLAG_CALIBRATION, "CALIBRATE");
    Serial.println("OK calibrate sent");
    return;
  }
  if (cmd == "arm") {
    if (!droneLinked()) { Serial.println("ERR not connected to drone"); return; }
    if (!droneTalking()) { Serial.println("ERR drone not answering yet (no video replies)"); return; }
    if (killUntilMs > millis()) { Serial.println("ERR kill in progress"); return; }
    armed = true; autoLanded = false; centreSticks(); lastSticksMs = millis();
    Serial.println("OK armed (deadman active: send ping or sticks at least every 600 ms)");
    return;
  }
  if (cmd == "takeoff" || cmd == "land") {
    if (!armed) { Serial.println("ERR not armed"); return; }
    centreSticks();
    queueFlags(FLAG_TAKEOFF_OR_LAND, cmd == "takeoff" ? "TAKEOFF" : "LAND");
    Serial.printf("OK %s sent\n", cmd.c_str());
    return;
  }
  if (cmd == "sticks") {
    if (!armed) { Serial.println("ERR not armed"); return; }
    int v[4]; int got = sscanf(args.c_str(), "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]);
    if (got != 4) { Serial.println("ERR usage: sticks <yaw> <pitch> <throttle> <roll> (-100..100)"); return; }
    for (int i = 0; i < 4; i++) v[i] = constrain(v[i], -100, 100);
    stickYaw = v[0]; stickPitch = v[1]; stickThr = v[2]; stickRoll = v[3];
    lastSticksMs = millis();
    Serial.printf("OK sticks %d %d %d %d\n", v[0], v[1], v[2], v[3]);
    return;
  }
  Serial.printf("ERR unknown command: %s\n", cmd.c_str());
}

static void maintainWifi() {
  if (droneLinked()) return;
  if (armed) disarm("drone wifi lost");
  uint32_t now = millis();
  if (now - lastScanMs < 5000) return;
  lastScanMs = now;
  int n = WiFi.scanNetworks();
  String best; int bestRssi = -1000;
  String pre = ssidPrefix; pre.toLowerCase();
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i), sl = s; sl.toLowerCase();
    if (sl.startsWith(pre) && WiFi.RSSI(i) > bestRssi) { best = s; bestRssi = WiFi.RSSI(i); }
  }
  WiFi.scanDelete();
  if (!best.length()) {
    Serial.printf("EVT searching: no network starting with %s (%d seen). Is the drone on?\n", ssidPrefix.c_str(), n);
    return;
  }
  droneSsid = best;
  Serial.printf("EVT joining %s rssi=%d\n", best.c_str(), bestRssi);
  WiFi.begin(best.c_str());  // the drone hotspot is open
  // Low TX power: the drone sits right next to the ESP32, and full-power Wi-Fi bursts
  // are a known cause of brownouts / USB dropouts on small boards.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(50);
  if (droneLinked()) {
    udp.begin(DRONE_PORT);
    udp2.begin(40123);
    Serial.printf("EVT connected %s ip=%s\n", best.c_str(), WiFi.localIP().toString().c_str());
  } else {
    Serial.println("EVT join failed, will retry");
    WiFi.disconnect();
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.setAutoReconnect(true);
  lastHostMs = millis();
  Serial.printf("EVT boot %s (disarmed)\n", FW_VERSION);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleLine(lineBuf); lineBuf = ""; }
    else if (lineBuf.length() < 480) lineBuf += c;
  }

  uint32_t now = millis();
  static uint32_t lastAlive = 0, loops = 0; loops++;
  if (debugAlive && now - lastAlive > 2000) { lastAlive = now; Serial.printf("EVT alive loops=%lu rx=%lu\n", (unsigned long)loops, (unsigned long)rxPackets); }
  maintainWifi();
  while (sniffR != sniffW) {
    SniffRec &r = sniffQ[sniffR];
    Serial.printf("SNF %u.%u.%u.%u:%u>%u.%u.%u.%u:%u len=%u ", r.src[0], r.src[1], r.src[2], r.src[3], r.sport,
                  r.dst[0], r.dst[1], r.dst[2], r.dst[3], r.dport, r.len);
    for (int i = 0; i < r.headLen; i++) Serial.printf("%02x", r.head[i]);
    Serial.println();
    sniffR = (sniffR + 1) % SNIFF_Q;
  }
  if (sniffUntil && (int32_t)(now - sniffUntil) > 0) {
    esp_wifi_set_promiscuous(false); sniffUntil = 0;
    Serial.printf("EVT sniff done seen=%lu dropped=%lu\n", (unsigned long)sniffSeen, (unsigned long)sniffDropped);
  }

  if (armed) {
    if (now - lastHostMs > LINK_LOSS_MS && !autoLanded) {
      autoLanded = true;
      centreSticks();
      queueFlags(FLAG_TAKEOFF_OR_LAND, "AUTO_LAND");
      Serial.println("EVT host silent: auto land sent, disarming");
    } else if (now - lastSticksMs > DEADMAN_MS && (stickYaw || stickPitch || stickThr || stickRoll)) {
      centreSticks();
      Serial.println("EVT deadman: sticks centred");
    }
  }

  // drain anything the drone sends back so the UDP buffer never fills
  int rxn;
  for (int budget = 8; budget > 0 && (rxn = udp.parsePacket()) > 0; budget--) {
    rxPackets++; rxBytes += rxn; rxFrom = udp.remoteIP().toString() + ":" + String(udp.remotePort());
    uint8_t tmp[16]; int k = udp.read(tmp, sizeof tmp);
    if (k > 0) { memcpy(rxFirst, tmp, k); rxFirstLen = k; }
    if (k >= 16 && tmp[0] == 0x93 && tmp[1] == 0x01) {  // video fragment: drone session is alive
      if (!droneTalking()) Serial.println("EVT drone session up (video replies arriving)");
      lastDroneRxMs = millis();
      lastFrameSeq = tmp[8] | (tmp[9] << 8) | ((uint32_t)tmp[10] << 16) | ((uint32_t)tmp[11] << 24);
      frameSeen = true;
    }
    udp.flush();
  }
  for (int budget = 8; budget > 0 && (rxn = udp2.parsePacket()) > 0; budget--) {
    rxPackets++; rxBytes += rxn; rxFrom = udp2.remoteIP().toString() + ":" + String(udp2.remotePort()) + "->40123";
    uint8_t tmp[16]; int k = udp2.read(tmp, sizeof tmp);
    if (k > 0) { memcpy(rxFirst, tmp, k); rxFirstLen = k; }
    udp2.flush();
  }

  if (droneLinked() && !sniffUntil && now - lastTxMs >= TX_PERIOD_MS) {  // stay quiet while sniffing
    lastTxMs = now;
    if (!droneTalking()) {
      // Like the app: only the startup packet until the drone answers. Sending control
      // packets first makes the drone hold the session without ever replying.
      if (armed) disarm("drone session lost");
      if (now - lastStartMs >= 200) {
        lastStartMs = now;
        const uint8_t start[] = {0xef, 0x00, 0x04, 0x00};
        udp.beginPacket(DRONE_IP, DRONE_PORT); udp.write(start, sizeof start); udp.endPacket();
      }
      return;
    }
    uint8_t flags = 0;
    if (killUntilMs > now) flags |= FLAG_STOP;
    if (pendingFlagPackets) { flags |= pendingFlags; pendingFlagPackets--; }
    uint8_t pkt[128];
    size_t n = buildPacket(pkt, flags, armed);
    udp.beginPacket(DRONE_IP, DRONE_PORT);
    udp.write(pkt, n);
    udp.endPacket();
    packetsSent++;
    if (autoLanded && !pendingFlagPackets && armed) disarm("auto land");
  }
}
