# Car → laptop message format (for Aaron)

The board on the car (ESP32 or UNO R4 WiFi) sends **one line of text per message** over Wi-Fi (UDP) to the laptop.
All numbers are in **centimetres**. Origin = **bottom-left corner** of the room, x to the right, y up.

You don't have to build these strings yourself: `iot_link.h` does it. You only call two functions.

## 1. Position (5–10 times per second)

```
POS,<x>,<y>,<h>,<rms>,<status>,<d1>,<d2>,<d3>
```

| Field | Meaning | Example |
|---|---|---|
| `x`, `y` | car position (cm) | `152.4`, `87.0` |
| `h` | height from the barometers (cm above the reference) | `0.0` |
| `rms` | least-squares RMS range mismatch (cm): how good the fix is | `3.8` |
| `status` | `OK` = real fix · `PRED` = MCL guess from last velocity · `NOFIX` = no position at all | `OK` |
| `d1`, `d2`, `d3` | raw UWB distance to beacon 1, 2, 3 (cm), same order as the beacons | `176.5`, `357.4`, `347.8` |

**Sample messages**
```
POS,152.4,87.0,0.0,3.8,OK,176.5,357.4,347.8
POS,158.9,90.2,0.0,9.5,PRED,,,
POS,,,,,NOFIX
POS,152.4,87.0,,,OK
```
* Leave a field **empty** if you don't have it (2nd and 4th examples). Only `x` and `y` are required.
* `PRED` positions show as a hollow orange arrow on the dashboard; after 3 s of only `PRED` the dashboard warns.
* More beacons later? Just add more distances at the end: `...,OK,d1,d2,d3,d4`.

## 2. Beacon positions (once at start, then every few seconds)

```
NODES,<x1>,<y1>,<x2>,<y2>,<x3>,<y3>
```
Sample: `NODES,0.0,0.0,500.0,0.0,250.0,400.0` → beacon 1 at (0,0), beacon 2 at (500,0), beacon 3 at (250,400) cm.

## 3. The code Aaron writes

```cpp
#include "arduino_secrets.h"
#include "iot_link.h"

float beacons[] = { 0, 0,  500, 0,  250, 400 };      // cm

void onCommand(char* line) { /* commands from the dashboard, e.g. CMD,STOP */ }

void setup() {
  Serial.begin(115200);
  iotBegin(SECRET_SSID, SECRET_PASS, onCommand);
}

void loop() {
  iotLoop();                                          // every loop, keep loop() fast (no long delay())

  // ... your UWB ranging + least squares / MCL here ...
  float d[3] = { d1, d2, d3 };                        // cm
  sendPosition(x, y, h, rms, "OK", d, 3);             // or "PRED" / "NOFIX"

  // every ~2 s:
  sendNodes(beacons, 3);

  if (!iotLinkOk()) { /* laptop silent for 1 s: stop the motors */ }
}
```
If you don't have a value, pass `IOT_NONE`, e.g. `sendPosition(x, y, IOT_NONE, IOT_NONE, "OK", nullptr, 0);`

## 3b. Setup messages (handled inside `iot_link.h` for you)

| Laptop → car | Car → laptop (automatic reply) | Effect in your code |
|---|---|---|
| `SETNODES,0,0,500,0,250,400` (cm) | `NODES,...` | `iotBeacons[]` / `iotBeaconCount` updated |
| `CALRANGE,<i>,<scale>,<offset_cm>` e.g. `CALRANGE,1,0.98500,-7.9` | `CAL,1,0.98500,-7.9` | `iotCorrect(i, raw)` = scale × raw + offset |
| `CMD,ZERO_H` | `ZEROED` (when you call `iotConfirmZero()`) | `iotZeroRequested` becomes true |

The laptop re-sends `SETNODES` and `CALRANGE` every time the board restarts (on its `HELLO`).

## 4. Laptop → car (what `onCommand` can receive)

| Line | Meaning |
|---|---|
| `GOTO,<x_mm>,<y_mm>` | drive to this point (**mm**) |
| `DRIVE,<left>,<right>` | manual drive, -255…255 each; stop if none arrives for 0.4 s |
| `CMD,STOP` / `CMD,RESUME` / `CMD,IDLE` | emergency stop / un-stop / stop driving |
| `PING` | beep / flash so people can find the car |
| `LED,MARK` / `LED,ARRIVED` / `LED,DONE` | feedback effects |

Heartbeat lines (`HB,...`) are handled inside `iot_link.h`; `iotLinkOk()` turns false if they stop for 1 s.

## 5. Optional: car status (5 times per second)

Only needed for battery / encoder / stuck detection on the dashboard (the current `car_uwb_wifi` sketch doesn't send it; the fake car in `bridge.py --sim` does):
```
TEL,<mode>,<estop 0/1>,<battery_mV>,<wifi_dBm>,<enc_left>,<enc_right>,<uptime_s>,<heading_deg>,<goal_dist_mm>,<motor_left>,<motor_right>
```
Sample: `TEL,GOTO,0,7900,-58,1204,1189,42,95,830,180,172`

## Ports
Car listens on UDP **4210**, laptop listens on UDP **4220**. The car finds the laptop by itself (broadcast), so no IP addresses need typing in.
