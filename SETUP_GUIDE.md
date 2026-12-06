# Team 15 IoT: setup guide

**What this does:** the car is the thing that's "lost". UWB beacons + a barometer work out where it is,
the board on the car sends that over Wi-Fi to a laptop, and the laptop shows the car **live on a map** (the dashboard).

```
3 beacon boards (A0 A1 A2)          run beacon_A0 / A1 / A2 (then they just need power)
        │ UWB: the car measures its distance to each beacon
        ▼
car board + LPS22 ──Wi-Fi──► laptop: bridge.py ──► dashboard in a browser
  runs car_uwb_wifi:          (phone hotspot)        http://localhost:8765
  Aaron's least squares → (x, y), floor/height
```

**Hardware:** all 4 boards are the red **Makerfabs ESP32 UWB DW3000** (an **ESP32-WROVER-E** + a **DW3000** UWB module, USB-C).
The ESP32 talks to the DW3000 directly, so **every board runs one of our sketches** and the car's board already has Wi-Fi.
No UNO R4 and no extra chips are needed.

| Board | Upload this (ready-made, nothing to edit) | Label it |
|---|---|---|
| Beacon 1 | `arduino/beacon_A0/beacon_A0.ino` | **A0 = N1** (also the timing master: must always be on) |
| Beacon 2 | `arduino/beacon_A1/beacon_A1.ino` | **A1 = N2** |
| Beacon 3 | `arduino/beacon_A2/beacon_A2.ino` | **A2 = N3** |
| Car | `arduino/car_uwb_wifi/car_uwb_wifi.ino` (put the hotspot in `arduino_secrets.h` first) | **CAR** |

How the code fits together:
* **UWB ranging** = Makerfabs' own "Multi Anchor + Multi Tag" example for this board (their radio code, unchanged).
  The only Team 15 changes: one car instead of eight, so the cycle is 200 ms instead of 1400 ms (about 4 positions/second).
* **Position + floor** = **Aaron's code, unchanged** (`Position2D.h`, `MauwbReport.h`, `BarometricFloor.h`, `Lps22Pressure.h`).
  The car writes each set of distances as a MaUWB-style `AT+RANGE=...` line so Aaron's parser and Python tools read it as-is.
* **Wi-Fi to the dashboard** = `iot_link.h` (same as before).

(Aaron's original `arduino/mauwb_position` in [his repo](https://github.com/AarZheng/ese-1110-final-project) is for Makerfabs' *MaUWB* boards with AT-command firmware. **Not our boards, don't upload it.**)

## Run everything on your PC (no hardware)

Aaron's code lives in [his repo](https://github.com/AarZheng/ese-1110-final-project). Clone it next to this one, then in VS Code's terminal:

```powershell
git clone https://github.com/AarZheng/ese-1110-final-project
cd ese-1110-final-project
python -B -m unittest discover -s tests -p "test_*.py"     # Aaron's 25 tests: should say OK
python uwb_position.py                                     # math demo: (100.000, 100.000) cm
python mauwb_serial.py track --replay examples/ranges.txt  # replays recorded UWB lines
npm test                                                   # Aaron's simulator tests (10 pass)
npm start                                                  # Aaron's 3D simulator → http://127.0.0.1:5173
```

Our dashboard doesn't need his repo. In a **second** terminal, from the folder that contains `Team15-IoT`, start it with a fake car:

```powershell
python Team15-IoT/bridge/bridge.py --sim                   # → http://localhost:8765
```

Ctrl+C stops either one.

* **Part 1** is for **Hridank**: get the laptop + Wi-Fi link working.
* **Part 2** is for **Aaron**: real positions + beacon setup in the dashboard.

---

## What you need

| Thing | Notes |
|---|---|
| The 4 red **ESP32 UWB DW3000** boards + a USB-C **data** cable | Some cables are charge-only: if no port shows up, try another |
| 3 **USB power banks** (or USB chargers) | Power for the beacons once they're flashed |
| **LPS22** barometer breakout (optional at first) | On the car board: SDA → GPIO **21**, SCL → GPIO **22**, 3V3, GND. Position works without it |
| Laptop with **Python 3.8+** | Check: `python --version`. Nothing else to install |
| **Arduino IDE 2** | + **esp32 by Espressif Systems** board package + **DW3000** library (below) |
| **Phone hotspot** | 2.4 GHz. iPhone: Personal Hotspot → **Maximize Compatibility** on. Campus Wi-Fi (AirPennNet) won't work |
| The `Team15-IoT` folder | Everything below lives in it |

### Arduino IDE setup (once)
1. Install **Arduino IDE 2**.
2. **Tools → Board → Boards Manager** → search **"esp32"** → install **esp32 by Espressif Systems** (tested with 4.0.0).
3. **DW3000 library**: on Hridank's PC it's already installed (`Documents\Arduino\libraries\Dw3000`).
   On another PC: download https://github.com/Makerfabs/Makerfabs-ESP32-UWB-DW3000 (Code → Download ZIP), unzip, and copy its **`Dw3000`** folder into `Documents\Arduino\libraries\`. Restart the IDE.
4. For **every** board: **Tools → Board → esp32 → ESP32 Dev Module**.

### Which sketch is which
| Folder | What it is | When to use it |
|---|---|---|
| `arduino/beacon_A0/`, `beacon_A1/`, `beacon_A2/` | **Beacon code**, ID already set | The 3 beacons |
| `arduino/car_uwb_wifi/` | **Car code**: UWB ranging + Aaron's position/floor code + Wi-Fi | The car |
| `arduino/relay_test/` | Fake car moving in a circle (no UWB) | Part 1: test Wi-Fi + dashboard first |
| `arduino/uwb_beacon/` | Same as the beacon_A* sketches, with the ID to edit yourself | Only if you add more beacons |

### Flash the beacons (once, about 5 minutes)
For **each** beacon board:
1. Plug it in by USB-C, open `beacon_A0` (then `beacon_A1`, `beacon_A2`).
2. **ESP32 Dev Module**, pick the port, **Upload**.
3. Serial Monitor (115200), press the board's **RST** button. It should say
   `# Team 15 beacon A0 (dashboard N1), timing master` and `# UWB radio OK, waiting for the car.`
4. Put a sticker on it (A0/N1, A1/N2, A2/N3).

Then unplug and power them from power banks. They keep their code.

Placeholder beacon positions until you measure (cm, from the bottom-left corner): **A0 = (0, 0)**, **A1 = (400, 0)**, **A2 = (0, 300)**.
Put the beacons there for a first test, or type the real positions in the dashboard's Developer view.

---

## Part 1: Hridank (laptop + Wi-Fi link), about 20 minutes

### 1. Flash the test sketch to the car board (no beacons needed yet)
1. Open `Team15-IoT/arduino/relay_test/relay_test.ino` (it uses `iot_link.h` in the same folder).
2. In the `arduino_secrets.h` tab, type the hotspot name and password:
   ```cpp
   #define SECRET_SSID "Hridank iPhone"
   #define SECRET_PASS "your-password"
   ```
3. **Tools → Board → esp32 → ESP32 Dev Module**, pick the port, **Upload** (→).
   If the upload won't start: hold the board's **FLASH/BOOT** button, tap **RST**, release, upload again.
4. **Tools → Serial Monitor**, **115200 baud**. You should see:
   ```
   [iot] Wi-Fi OK. Car IP: 172.20.10.4   signal: -48 dBm
   [iot] looking for the laptop (start bridge.py on it)...
   ```

### 2. Start the laptop side
1. Connect the **laptop to the same hotspot**.
2. In VS Code (or any terminal), open `Team15-IoT/bridge` and run:
   ```
   python bridge.py
   ```
3. Windows firewall pop-up: tick **Private networks** → **Allow**. (If you miss it, the car never connects.)
4. Open the address it prints, normally **http://localhost:8765**. (Don't double-click `dashboard.html`.)

### 3. Check it works
- [ ] Serial Monitor says `[iot] laptop found at 172.20.10.x`
- [ ] Dashboard header: **Car online** and **Position live · ~5 Hz**
- [ ] A dot moves in a circle on the map, with 3 beacons (N1, N2, N3)
- [ ] Press **Ping car** → Serial Monitor prints `[from laptop] PING`
- [ ] Stop `bridge.py` (Ctrl+C) → within a second the Serial Monitor says `laptop not heard ...`

All five ticked = the IoT link works. **Hand off to Aaron.**

> No board handy? `python bridge.py --sim` runs a fake car so you can practise with the dashboard.

---

## Part 2: Aaron (real car + beacon setup)

### A. Flash the car
1. Beacons flashed and powered (see **Flash the beacons**). **A0 must be on**: the car syncs its timing to it.
2. (Optional) wire the LPS22 to the car board: SDA → GPIO 21, SCL → GPIO 22, 3V3, GND.
3. Open `arduino/car_uwb_wifi/car_uwb_wifi.ino`. Your settings are near the top: `ANCHORS`, `TAG_HEIGHT_CM`; floors in `BuildingFloors.h`.
4. Put the hotspot name/password in `arduino_secrets.h`.
5. **ESP32 Dev Module** → Upload → Serial Monitor 115200 (**Both NL & CR**). You should see:
   ```
   # UWB radio OK. Waiting for beacon A0's timing signal...
   AT+RANGE=tid:0,mask:07,seq:12,range:(152,310,228,0,0,0,0,0),ancid:(0,1,2,-1,-1,-1,-1,-1)
   {"type":"position","status":"ok","tag_id":0,"sequence":12,"x_cm":...,"y_cm":...}
   ```
   `mask:07` = all 3 beacons answered. Your Python tools work on this output too:
   `python mauwb_serial.py track --port COM5 --layout anchors.local.json` (close Serial Monitor first).
6. Run `python bridge.py` on the laptop (same hotspot) and open the dashboard: the car's real position should appear.

What the `[IoT]` lines do (same as in your sketch before):
* After each good fix: `sendPosition(x, y, building height, rms, "OK", raw ranges, 3)`. Non-ok statuses (stale, poor_fit …) send `NOFIX`.
* Beacon positions from the dashboard replace `ANCHORS[i].x / .y` (z stays as you surveyed it).
* Range calibration from the dashboard is applied to the ranges **before** `estimatePosition`; the **raw** ranges are sent so the dashboard can calibrate.
* Dashboard **Zero height here** = `CAL_FLOOR <KNOWN_BOOT_FLOOR>` (floor 1 by default): the car must be standing still on that floor.
* **Dashboard N1, N2, N3 = `ANCHORS[0..2]` = beacons A0, A1, A2.**

### B. Set up the beacons in the dashboard (Developer view)
Run `python bridge.py`, open the dashboard, click **Developer** (top left). Work down the steps:

1. **Room**: type the room's width × length in cm (optional, draws the outline).
2. **Beacons**: tape-measure each beacon (A0 = N1, A1 = N2, A2 = N3) from the (0, 0) corner, type x, y (or press **Place** and click the floor in the 3D view), then **Save & send to car**. The chip should turn **car matches ✓**.
3. **Distance calibration** (UWB usually reads a bit long, and this board's antenna delay is uncalibrated):
   - Hold the car still at a measured distance from **one** beacon, e.g. 100 cm.
   - Wait until the live reading stops changing, type `100`, press **Record** (it refuses if the car is still moving).
   - Repeat at 200 and 300 cm, and for each beacon.
   - Press **Send calibration to car** → **car matches ✓**.
4. **Height**: car standing still on floor 1 → **Zero height here** (runs `CAL_FLOOR 1`, takes about 3 s). Needs the LPS22.
5. **Accuracy check**: put the car on 3+ taped spots you measured, type each spot's x, y (or click it on the floor in the 3D view), **Record**. Aim for an average error under ~15 cm.

The **"What has to match real life"** list at the top of the Developer view turns green ✓ as each item is done.
Everything is saved in `bridge/setup.json` and re-sent to the car automatically whenever it restarts.
(Calibration on the board itself lives in RAM, so this resend is what keeps it after a reboot.)

Message details: [MESSAGE_FORMAT.md](MESSAGE_FORMAT.md).

---

## What must be the same in real life, the code and the dashboard

| Variable | Real life | Code | Dashboard | How it's kept in sync |
|---|---|---|---|---|
| **Units** | tape measure in cm | everything in cm | shows m/cm/mm | Fixed: car always sends cm |
| **Origin + axes** | (0, 0) = bottom-left corner, x right, y up | same | same | Agree once; the accuracy check proves it |
| **Beacon positions** | where A0, A1, A2 physically are | `ANCHORS[]` (x, y replaced by the dashboard's) | Setup → Beacons | Dashboard sends `SETNODES`, car confirms with `NODES` |
| **Beacon order** | which box is A0 / A1 / A2 | beacon sketch `ANCHOR_ID` 0xA0/0xA1/0xA2 | N1, N2, N3 | Sticker each box **A0 = N1**, **A1 = N2**, **A2 = N3** |
| **Beacon height (z)** | antenna height of each beacon | `ANCHORS[i].z` | not shown | Only in the car sketch: measure and set before uploading |
| **Car antenna height** | car antenna height | `TAG_HEIGHT_CM` | not shown | Only in the car sketch |
| **Timing** | — | `TDMA_FRAME_MS = 200` in beacon AND car sketches | — | Must be equal, or the car never syncs |
| **Distance calibration** | tape-measured | applied before `estimatePosition` | Setup → Calibration | Dashboard sends `CALRANGE`, car confirms with `CAL` |
| **Floor / barometer zero** | car on a known floor | `CAL_FLOOR`, `BuildingFloors.h` | Setup → Height | Dashboard sends `CMD,ZERO_H`, car replies `ZEROED` |
| **Wi-Fi + ports** | phone hotspot | `arduino_secrets.h`, ports 4210/4220 | `bridge.py` | Same hotspot; ports are fixed |
| **Room size** | measured | not needed | Setup → Room | Display only |

Most "position is wrong" problems are two beacons swapped, so **label the boxes** with A0/N1, A1/N2, A2/N3 and their x, y.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| Upload fails / port not found | Try another USB-C cable (some are charge-only). Or hold **FLASH/BOOT**, tap **RST**, release, upload again |
| Compile error `dw3000.h: No such file` | DW3000 library not installed: see **Arduino IDE setup** step 3 |
| `IDLE FAILED` / `UWB radio FAILED` | Board must be **ESP32 Dev Module**; press RST. Still failing = check it's the DW3000 board |
| Car says `stale_no_beacon_A0` | Beacon A0 is off or out of range (the car needs A0's timing signal), or `TDMA_FRAME_MS` differs between sketches |
| `mask:` isn't `07` | A beacon is missing: `03` = no A2, `05` = no A1, `06` = no A0 |
| `# LPS22 unavailable` | Not wired (fine: position still works), or SDA/SCL swapped (SDA = 21, SCL = 22) |
| Serial: `Wi-Fi failed` | Wrong password, or the hotspot is 5 GHz only (turn on Maximize Compatibility) |
| Serial never says `laptop found` | Laptop not on the same hotspot, or Windows Firewall blocked Python (allow it on Private networks) |
| Dashboard: car online but no position | Car Serial Monitor shows `insufficient_anchors` / `stale`: check A0–A2 are powered |
| `localhost:8765` shows something else | Another program uses that port: `bridge.py` prints the address it actually picked |
| Dashboard: "The bridge isn't running" | Start `python bridge.py` again |
| Car shows up mirrored or in the wrong spot | Beacons swapped, or origin/axes differ: do the accuracy check |
| "Beacon positions: car is different" | Press **Save & send to car** in Setup → Beacons |
| Distances all off by the same amount | Normal for uncalibrated boards: do the distance calibration (Setup step 3) |
| Position jumps around | Do the distance calibration; keep beacons high with nothing blocking them; keep antennas away from metal |
