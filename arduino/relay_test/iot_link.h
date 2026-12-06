// iot_link.h - Wi-Fi link between the car's board and the laptop dashboard (bridge.py)
// -------------------------------------------------------------------------------------
// Works on:  any ESP32 board, or the Arduino UNO R4 WiFi. (A plain Arduino UNO has no Wi-Fi.)
// Use it:    copy this file into your sketch folder, then in your .ino:
//
//              #include "arduino_secrets.h"   // SECRET_SSID / SECRET_PASS
//              #include "iot_link.h"
//
//              void onCommand(char* line) { /* GOTO,x,y  DRIVE,l,r  CMD,STOP ... */ }
//
//              void setup() { Serial.begin(115200); iotBegin(SECRET_SSID, SECRET_PASS, onCommand); }
//              void loop()  {
//                iotLoop();                                            // call every loop, never block for long
//                sendPosition(x, y, h, rms, "OK", distances, 3);      // whenever you have a new position (cm)
//                if (!iotLinkOk()) { /* laptop silent > 1 s: stop the motors */ }
//              }
//
// Message format: see MESSAGE_FORMAT.md. Numbers are sent in centimetres with 1 decimal.

#pragma once
#include <Arduino.h>
#include <math.h>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32)
  #include <WiFi.h>
#elif defined(ARDUINO_UNOR4_WIFI)
  #include <WiFiS3.h>
#else
  #error "iot_link.h needs a board with Wi-Fi: an ESP32 or an Arduino UNO R4 WiFi"
#endif
#include <WiFiUdp.h>

#ifndef IOT_CAR_PORT
#define IOT_CAR_PORT 4210          // the car listens here
#endif
#ifndef IOT_BRIDGE_PORT
#define IOT_BRIDGE_PORT 4220       // the laptop (bridge.py) listens here
#endif
#ifndef IOT_LINK_TIMEOUT_MS
#define IOT_LINK_TIMEOUT_MS 1000   // laptop silent this long -> iotLinkOk() is false
#endif
#ifndef IOT_ECHO
#define IOT_ECHO 1                 // 1 = also print what is sent to the Serial Monitor (first few lines)
#endif

#define IOT_NONE NAN               // use for a value you don't have, e.g. sendPosition(x, y, IOT_NONE, ...)

#ifndef IOT_MAX_BEACONS
#define IOT_MAX_BEACONS 8
#endif

// ---- setup that the dashboard's Setup tab keeps in sync (read these in your position code) ----
float iotBeacons[2 * IOT_MAX_BEACONS];   // beacon positions in cm: x1, y1, x2, y2, ...  (N1 = d1, N2 = d2 ...)
int   iotBeaconCount = 0;                // how many beacons
float iotCalScale[IOT_MAX_BEACONS];      // range calibration per beacon: corrected = scale * raw + offset
float iotCalOffset[IOT_MAX_BEACONS];
bool  iotZeroRequested = false;          // dashboard pressed "Zero height": zero your barometer, then call iotConfirmZero()

static WiFiUDP iot_udp;
static IPAddress iot_bridge;
static bool iot_bridgeKnown = false, iot_welcomed = false, iot_up = false;
static unsigned long iot_lastHeard = 0, iot_lastHello = 0, iot_lastTry = 0;
static bool iot_connecting = false;          // Wi-Fi join in progress (doesn't block loop(), so UWB keeps running)
static unsigned long iot_connectStart = 0;
static const char* iot_ssid = nullptr;
static const char* iot_pass = nullptr;
static void (*iot_onCommand)(char* line) = nullptr;
static int iot_echoLeft = 12;

// ---------------------------------------------------------------- low level
static IPAddress iotBroadcastIp() {
  IPAddress ip = WiFi.localIP(), m = WiFi.subnetMask();
  return IPAddress(ip[0] | (~m[0] & 0xFF), ip[1] | (~m[1] & 0xFF), ip[2] | (~m[2] & 0xFF), ip[3] | (~m[3] & 0xFF));
}

// Send one text line to the laptop. Until the laptop has answered, it is broadcast on the Wi-Fi.
static void iotSendLine(const char* s) {
  if (!iot_up) return;
  iot_udp.beginPacket(iot_bridgeKnown ? iot_bridge : iotBroadcastIp(), IOT_BRIDGE_PORT);
  iot_udp.write((const uint8_t*)s, strlen(s));
  iot_udp.endPacket();
#if IOT_ECHO
  if (iot_echoLeft > 0 && strncmp(s, "HELLO", 5) != 0) {
    iot_echoLeft--;
    Serial.print("[iot] sent: "); Serial.println(s);
    if (iot_echoLeft == 0) Serial.println("[iot] (stopping the echo of sent lines)");
  }
#endif
}

// Append ",<number with 1 decimal>" to buf, or just "," if the value is NAN (unknown).
// Done by hand so it also works on boards whose printf can't print floats.
static void iotAddNum(char* buf, size_t cap, float v) {
  size_t n = strlen(buf);
  if (n + 16 >= cap) return;
  buf[n++] = ','; buf[n] = 0;
  if (isnan(v) || isinf(v)) return;
  long t = lroundf(v * 10.0f);
  bool neg = t < 0;
  if (neg) t = -t;
  snprintf(buf + n, cap - n, "%s%ld.%ld", neg ? "-" : "", t / 10, t % 10);
}

// ---------------------------------------------------------------- what Aaron calls
// x, y, h, rms and distances in CENTIMETRES. status: "OK", "PRED" (MCL guess) or "NOFIX" (no position).
// d = array of distances to each beacon (or nullptr), nd = how many.
static void sendPosition(float x, float y, float h, float rms, const char* status, const float* d, int nd) {
  char buf[200] = "POS";
  iotAddNum(buf, sizeof(buf), x);
  iotAddNum(buf, sizeof(buf), y);
  iotAddNum(buf, sizeof(buf), h);
  iotAddNum(buf, sizeof(buf), rms);
  size_t n = strlen(buf);
  snprintf(buf + n, sizeof(buf) - n, ",%s", status ? status : "OK");
  for (int i = 0; d && i < nd; i++) iotAddNum(buf, sizeof(buf), d[i]);
  iotSendLine(buf);
}

// Beacon (node) positions in centimetres: xy = {x1, y1, x2, y2, ...}, n = number of beacons.
// Send it once at start and then every few seconds (cheap, and the dashboard needs it for the map).
static void sendNodes(const float* xy, int n) {
  char buf[200] = "NODES";
  for (int i = 0; i < 2 * n; i++) iotAddNum(buf, sizeof(buf), xy[i]);
  iotSendLine(buf);
}

// Starting beacon positions (cm) used until the dashboard sends its own. xy = {x1, y1, x2, y2, ...}
static void iotSetBeacons(const float* xy, int n) {
  if (n > IOT_MAX_BEACONS) n = IOT_MAX_BEACONS;
  for (int i = 0; i < 2 * n; i++) iotBeacons[i] = xy[i];
  iotBeaconCount = n;
}

// Apply the dashboard's range calibration to a raw UWB distance from beacon i (0 = N1). cm in, cm out.
static float iotCorrect(int i, float raw) {
  if (i < 0 || i >= IOT_MAX_BEACONS) return raw;
  return iotCalScale[i] * raw + iotCalOffset[i];
}

// Call after you have zeroed the barometer (when iotZeroRequested was true).
static void iotConfirmZero() { iotZeroRequested = false; iotSendLine("ZEROED"); }

// True while the laptop is talking to us (heartbeat heard in the last second). Stop the motors when false.
static bool iotLinkOk() { return iot_bridgeKnown && millis() - iot_lastHeard < IOT_LINK_TIMEOUT_MS; }

// Use a fixed laptop address instead of finding it automatically (only if broadcasts don't work on your hotspot).
static void iotSetBridge(IPAddress ip) { iot_bridge = ip; iot_bridgeKnown = true; }

// ---------------------------------------------------------------- connection
// Start joining Wi-Fi. Returns at once: iotLoop() notices when it's connected (or gives up after 15 s and retries),
// so the rest of loop() (UWB ranging, barometer) keeps running while there's no hotspot.
static void iotConnect() {
  Serial.print("[iot] connecting to Wi-Fi \""); Serial.print(iot_ssid); Serial.println("\" ...");
#if defined(ARDUINO_ARCH_ESP32)
  WiFi.mode(WIFI_STA);
#endif
  WiFi.begin(iot_ssid, iot_pass);
  iot_connecting = true;
  iot_connectStart = millis();
}

static void iotOnConnected() {
  iot_connecting = false;
  iot_udp.begin(IOT_CAR_PORT);
  iot_up = true;
  Serial.print("[iot] Wi-Fi OK. Car IP: "); Serial.print(WiFi.localIP());
  Serial.print("   signal: "); Serial.print(WiFi.RSSI()); Serial.println(" dBm");
  Serial.println("[iot] looking for the laptop (start bridge.py on it)...");
}

// Setup messages from the dashboard (SETNODES / CALRANGE / CMD,ZERO_H) are handled here, not in onCommand.
static bool iotHandleSetup(char* line) {
  if (strncmp(line, "SETNODES,", 9) == 0) {            // SETNODES,x1,y1,x2,y2,...  (cm)
    float v[2 * IOT_MAX_BEACONS]; int n = 0;
    for (char* t = strtok(line + 9, ","); t && n < 2 * IOT_MAX_BEACONS; t = strtok(NULL, ",")) v[n++] = atof(t);
    iotSetBeacons(v, n / 2);
    sendNodes(iotBeacons, iotBeaconCount);              // confirm, so the dashboard shows "car matches"
    Serial.print("[iot] beacons updated from dashboard: "); Serial.println(iotBeaconCount);
    return true;
  }
  if (strncmp(line, "CALRANGE,", 9) == 0) {            // CALRANGE,<i 1-based>,<scale>,<offset_cm>
    char* t = strtok(line + 9, ","); int i = t ? atoi(t) - 1 : -1;
    t = strtok(NULL, ","); float sc = t ? atof(t) : 1.0f;
    t = strtok(NULL, ","); float off = t ? atof(t) : 0.0f;
    if (i >= 0 && i < IOT_MAX_BEACONS) {
      iotCalScale[i] = sc; iotCalOffset[i] = off;
      char buf[64] = "CAL,"; size_t n = strlen(buf);
      snprintf(buf + n, sizeof(buf) - n, "%d,%ld.%05ld", i + 1, (long)sc, (long)(fabsf(sc - (long)sc) * 100000 + 0.5f));
      iotAddNum(buf, sizeof(buf), off);                 // confirm, so the dashboard shows "car matches"
      iotSendLine(buf);
      Serial.print("[iot] calibration for N"); Serial.print(i + 1); Serial.println(" updated");
    }
    return true;
  }
  if (strcmp(line, "CMD,ZERO_H") == 0) {
    iotZeroRequested = true;
    Serial.println("[iot] dashboard asked to zero the height");
    if (iot_onCommand) iot_onCommand(line);             // also tell your code, in case it wants to react
    return true;
  }
  return false;
}

static void iotBegin(const char* ssid, const char* pass, void (*onCommand)(char* line)) {
  for (int i = 0; i < IOT_MAX_BEACONS; i++) { iotCalScale[i] = 1.0f; iotCalOffset[i] = 0.0f; }
  iot_ssid = ssid; iot_pass = pass; iot_onCommand = onCommand;
  iotConnect();
  iot_lastTry = millis();
}

// Call every time through loop(). Keeps Wi-Fi up, finds the laptop, reads commands.
static void iotLoop() {
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0, 0, 0, 0)) {
    if (iot_up) { iot_up = false; iot_welcomed = false; Serial.println("[iot] Wi-Fi lost"); }
    if (iot_connecting && millis() - iot_connectStart > 15000) {
      iot_connecting = false; iot_lastTry = millis();
      Serial.println("[iot] Wi-Fi failed (2.4 GHz? right name/password in arduino_secrets.h?), retrying in 5 s");
    }
    if (!iot_connecting && millis() - iot_lastTry > 5000) { iot_lastTry = millis(); iotConnect(); }
    return;
  }
  if (!iot_up) iotOnConnected();                         // just joined (or Wi-Fi came back on its own)

  static char rx[200];
  int n;
  while ((n = iot_udp.parsePacket()) > 0) {
    int len = iot_udp.read((uint8_t*)rx, sizeof(rx) - 1);
    if (len <= 0) continue;
    rx[len] = 0;
    while (len > 0 && (rx[len - 1] == '\n' || rx[len - 1] == '\r')) rx[--len] = 0;
    iot_bridge = iot_udp.remoteIP();
    iot_bridgeKnown = true;
    iot_lastHeard = millis();
    if (!iot_welcomed) { iot_welcomed = true; Serial.print("[iot] laptop found at "); Serial.println(iot_bridge); }
    if (strncmp(rx, "HB", 2) == 0 || strcmp(rx, "WELCOME") == 0) continue;   // heartbeat: nothing to do
    if (strncmp(rx, "POSE", 4) == 0) continue;                                // our own position echoed back
    if (iotHandleSetup(rx)) continue;                                         // beacons / calibration / zero
    if (iot_onCommand) iot_onCommand(rx);
  }
  if (!iot_welcomed && millis() - iot_lastHello > 1000) { iot_lastHello = millis(); iotSendLine("HELLO,1"); }

  static unsigned long lastNodes = 0;                   // keep the dashboard's map in sync with what we use
  if (iotBeaconCount > 0 && millis() - lastNodes > 2000) { lastNodes = millis(); sendNodes(iotBeacons, iotBeaconCount); }
}
