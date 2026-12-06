// relay_test.ino - test the car <-> laptop link with FAKE positions (no UWB needed)
// -------------------------------------------------------------------------------
// Board: Arduino UNO R4 WiFi  (an ESP32 board also works)
// 1. Put your hotspot name/password in arduino_secrets.h
// 2. Upload, open the Serial Monitor at 115200
// 3. On the laptop (same hotspot):  python bridge.py   and open the address it prints
// You should see a robot driving in a circle on the dashboard, with the beacons, height and distances.
// Dashboard buttons show up here in the Serial Monitor. The Setup tab's beacon positions,
// calibration and "Zero height" are received automatically (see iot_link.h).
//
// HANDOFF TO AARON: keep this file's structure. Replace the "FAKE DATA" block in loop()
// with the real UWB ranging + least squares. Nothing else needs to change.

#include "arduino_secrets.h"
#include "iot_link.h"

// Starting beacon positions in cm (x1, y1, x2, y2, x3, y3), origin = bottom-left corner.
// The dashboard's Setup tab overwrites these over Wi-Fi (iotBeacons / iotBeaconCount).
float startBeacons[] = { 0, 0,   500, 0,   250, 400 };

void onCommand(char* line) {          // everything else the dashboard sends: GOTO, DRIVE, CMD,STOP, PING ...
  Serial.print("[from laptop] ");
  Serial.println(line);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== Team 15 relay test: sends a fake car moving in a circle ===");
  iotSetBeacons(startBeacons, 3);
  iotBegin(SECRET_SSID, SECRET_PASS, onCommand);
}

void loop() {
  iotLoop();                                          // keep this first, and never block loop() for long

  if (iotZeroRequested) {                             // dashboard pressed "Zero height here"
    // AARON: store the current barometer reading as the zero reference here
    iotConfirmZero();
  }

  static unsigned long lastPos = 0, lastWarn = 0;
  if (millis() - lastPos >= 200) {                    // 5 positions per second
    lastPos = millis();

    // ---------------- FAKE DATA (Aaron replaces this block) ----------------
    float t = millis() / 1000.0f;
    float x = 250 + 120 * cosf(t / 4);                // cm
    float y = 180 + 100 * sinf(t / 4);                // cm
    float h = 0.0;                                    // cm above the reference barometer
    float rms = 4.0;                                  // cm, least-squares range mismatch
    float d[IOT_MAX_BEACONS];                         // raw distance to each beacon, cm
    for (int i = 0; i < iotBeaconCount; i++)
      d[i] = sqrtf(sq(x - iotBeacons[2 * i]) + sq(y - iotBeacons[2 * i + 1]));
    const char* status = ((int)t % 20 >= 17) ? "PRED" : "OK";   // every 20 s: 3 s of "MCL guess only"
    // Real code: use iotCorrect(i, d[i]) for the least-squares math, but SEND the raw d[i]
    // (the dashboard calibrates from the raw values).
    // ------------------------------------------------------------------------

    sendPosition(x, y, h, rms, status, d, iotBeaconCount);
  }

  if (!iotLinkOk() && millis() - lastWarn > 3000) {   // what the real car would do: stop the motors
    lastWarn = millis();
    Serial.println("[relay] laptop not heard in the last second -> real car would STOP here");
  }
}
