# Team 15 · Find the lost car (indoor UWB + barometer tracking)

The **car is the thing that's lost**. Three UWB **beacons** stand around the room. The car measures its distance to each beacon,
works out its own (x, y) with **Aaron's least-squares code**, adds its height from a **barometer**, and sends that over **Wi-Fi**
to a laptop. The laptop shows the car **live in Aaron-style 3D** in a browser dashboard.

```
 beacon A0 (N1)   beacon A1 (N2)   beacon A2 (N3)        ← 3 red Makerfabs ESP32 UWB DW3000 boards, on power banks
        \               |               /
         \     UWB distances (~4 per second)
          \             |             /
            car board (same red board) + LPS22 barometer
            runs car_uwb_wifi: distances → Aaron's solver → (x, y) + height
                        │  Wi-Fi (phone hotspot), UDP
                        ▼
            laptop: python bridge.py  ──►  http://localhost:8765  (Track / Developer / Simulator)
```

> ## ⚠️ Status: not tested on real hardware yet
>
> **None of the board code has run on the real boards yet.** It compiles, but nobody has seen the car measure distances or post a position.
>
> | Part | Status |
> |---|---|
> | `beacon_A0/A1/A2`, `car_uwb_wifi`, `relay_test` | ✅ **Compile** (esp32 core 4.0.0, ESP32 Dev Module). ❌ **Never run on a board** |
> | Ranging (Makerfabs DW3000 code) | Radio code is Makerfabs' own example, but our change (200 ms cycle, 3 beacons instead of 8) is **untested** |
> | Position math | Aaron's solver: his 25 Python + 10 JS tests pass, and the car's `AT+RANGE` line format was checked against his parser (replay gives the expected (100, 99.5) cm). **Not yet run on the ESP32 with real distances** |
> | Wi-Fi car → laptop | Message handling tested only against a **fake car on the laptop**. `iot_link.h` has **never run on a real board**, and its Wi-Fi connect logic was changed to non-blocking (untested) |
> | Barometer (LPS22) | Aaron's code, **not wired or tested** on this board (GPIO 21/22) |
> | Dashboard (`bridge.py` + `dashboard.html`) | ✅ Tested in the browser with the **simulated car** (`--sim`): Track / Developer / Simulator views, beacon placing, pins, signal-lost state. **Not yet with a real car** |
>
> **First real test:** upload `beacon_A0`–`A2` and `car_uwb_wifi`, power all 4, open the car's Serial Monitor (115200) and look for `mask:07` lines
> and `{"type":"position","status":"ok",...}`. Then run `python bridge.py` and check the car shows up on the dashboard.
> Please update this box when that works (or post what you see if it doesn't).

**Get the code:** `git clone https://github.com/Hridanknaks/Team15-IoT` (or on GitHub: **Code → Download ZIP**, then unzip).

Detailed step-by-step instructions with checkboxes and troubleshooting: **[SETUP_GUIDE.md](SETUP_GUIDE.md)**.
Wire format between car and laptop: **[MESSAGE_FORMAT.md](MESSAGE_FORMAT.md)**.

---

## 1. The folders

Everything needed to run the system is in this repo. Aaron's position + barometer code is already copied into
`arduino/car_uwb_wifi/` (unchanged), and his simulator is bundled as `bridge/lab.html`.

```
Team15-IoT/
├─ arduino/
│  ├─ beacon_A0/beacon_A0.ino       → upload to beacon 1 (label it A0 = N1). Timing master: must always be on
│  ├─ beacon_A1/beacon_A1.ino       → upload to beacon 2 (label it A1 = N2)
│  ├─ beacon_A2/beacon_A2.ino       → upload to beacon 3 (label it A2 = N3)
│  ├─ car_uwb_wifi/                 → upload to the CAR board (put the hotspot in arduino_secrets.h first)
│  │    car_uwb_wifi.ino              Makerfabs tag ranging + Aaron's code + Wi-Fi
│  │    Position2D.h, MauwbReport.h, BarometricFloor.h, BuildingFloors.h, Lps22Pressure.h   ← Aaron's files (unchanged)
│  │    iot_link.h                    Wi-Fi link to the laptop
│  │    arduino_secrets.h             hotspot name + password (placeholders: never commit your real ones)
│  ├─ relay_test/                   → optional test: fake car on any ESP32, checks Wi-Fi + dashboard without UWB
│  └─ uwb_beacon/                   → beacon template with ANCHOR_ID to edit (only for adding beacon A3+)
├─ bridge/
│  ├─ bridge.py                     → the laptop program: talks to the car (UDP) and serves the dashboard
│  ├─ dashboard.html                → the dashboard (Aaron's colours + 3D view, live data)
│  ├─ lab.html                      → Aaron's simulator (built from his repo, 3-beacon default)
│  ├─ pose_client.py                → optional: send positions from a Python script instead of the car
│  └─ setup.json                    → created when you save in the Developer view (not in git)
└─ README.md  SETUP_GUIDE.md  MESSAGE_FORMAT.md  AGENTS.md  CLAUDE.md
```

**Aaron's repo**: [https://github.com/AarZheng/ese-1110-final-project](https://github.com/AarZheng/ese-1110-final-project) has his Python solver + serial/replay tools, the simulator source and tests.
Its `arduino/mauwb_position` sketch is for Makerfabs *MaUWB* (AT-command) boards and **does not run on our red boards**.

### Which code runs where

| Device | Code | How it's set |
|---|---|---|
| Beacon 1 | `arduino/beacon_A0` | `ANCHOR_ID 0xA0` (preset) |
| Beacon 2 | `arduino/beacon_A1` | `ANCHOR_ID 0xA1` (preset) |
| Beacon 3 | `arduino/beacon_A2` | `ANCHOR_ID 0xA2` (preset) |
| Car | `arduino/car_uwb_wifi` | `arduino_secrets.h` (hotspot), `ANCHORS`/`TAG_HEIGHT_CM` at the top |
| Laptop | `bridge/bridge.py` + `bridge/dashboard.html` | nothing to set; beacon positions + calibration are entered in the dashboard |

---

## 2. One-time PC setup

| What | How |
|---|---|
| Arduino IDE 2 | arduino.cc/en/software |
| ESP32 boards | IDE: **Tools → Board → Boards Manager → "esp32" by Espressif** (tested with **4.0.0**) |
| DW3000 library | Download https://github.com/Makerfabs/Makerfabs-ESP32-UWB-DW3000 (Code → Download ZIP), copy its **`Dw3000`** folder into `Documents\Arduino\libraries\`, restart the IDE. |
| Board to select | **Tools → Board → esp32 → ESP32 Dev Module** (for all 4 boards) |
| Python | 3.8 or newer. The dashboard needs **no** extra packages |
| Node.js (optional) | only for Aaron's simulator tests / rebuild |
| Phone hotspot | 2.4 GHz (iPhone: Personal Hotspot → **Maximize Compatibility**). Campus Wi-Fi won't work |

---

## 3. Run it (real hardware)

1. **Flash the beacons**: open `arduino/beacon_A0/beacon_A0.ino`, plug in beacon 1, Upload. Same for `beacon_A1`, `beacon_A2`.
   Serial Monitor (115200) shows `# Team 15 beacon A0 (dashboard N1), timing master`. Sticker each box. Power them from power banks.
2. **Flash the car**: open `arduino/car_uwb_wifi/car_uwb_wifi.ino`, type the hotspot in the `arduino_secrets.h` tab, Upload.
   Serial Monitor should show `# UWB radio OK`, then `AT+RANGE=...mask:07...` lines and `{"type":"position","status":"ok",...}`.
   (`mask:07` = all 3 beacons heard.)
3. **Start the dashboard**: laptop on the **same hotspot**, then in a terminal:
   ```powershell
   cd Team15-IoT/bridge
   python bridge.py
   ```
   Allow Python through the Windows firewall (Private networks), open **http://localhost:8765**.
4. **Developer view** (once per room): enter where the beacons are, calibrate distances, zero the height, check accuracy.
5. **Track view**: watch the car.

## 4. The dashboard

One page, three views (top right):

| View | Who | What's on it |
|---|---|---|
| **Track** | rescue team | Aaron-style **3D view of the room** with the car (live), its trail, beacons with distance beams, pinned spots. Status card: **Car located** / **Signal lost, last seen x, y, N s ago**. Known-beacons table (range + residual), pinned locations, alerts. **Pin this location** (M), **Ping car** (P) |
| **Developer** | whoever sets up the room (Aaron) | Same 3D view + a checklist of everything that must match real life, then steps: 0 plan beacon spots, 1 room size, 2 beacon positions (type them or press **Place** and click the floor in 3D), 3 distance calibration, 4 height zero, 5 accuracy check, live ranges/residuals, car & link status, CSV export |
| **Simulator** | planning | Aaron's Localization Lab (3 beacons, car model) to try layouts and noise before placing beacons |

3D controls: drag = orbit, scroll = zoom, **3D / Top / Side** menu, **Re-centre**.
The drawn car is smoothed (about 0.35 s) so UWB jitter doesn't make it twitch. The numbers shown are the raw fixes.

## 5. Run without hardware

```powershell
cd Team15-IoT/bridge
python bridge.py --sim          # fake car that wanders around a 4 × 3 m room with 3 beacons → http://localhost:8765
```
The purple **Simulation (fake car)** chip means none of it is real. Stop with Ctrl+C, then run `python bridge.py` for the real car.

Aaron's code on its own:
```powershell
git clone https://github.com/AarZheng/ese-1110-final-project
cd ese-1110-final-project
python -B -m unittest discover -s tests -p "test_*.py"     # 25 tests, should say OK
python uwb_position.py                                     # solver demo → (100.000, 100.000) cm
python mauwb_serial.py track --replay examples/ranges.txt  # replays recorded range lines
npm test                                                   # simulator tests (10 pass)
npm run build                                              # rebuilds index.html (the Simulator view uses it)
```

## 6. How the car code works (car_uwb_wifi.ino)

1. **Ranging** (Makerfabs' multi-anchor/multi-tag example, radio code unchanged): beacon A0 broadcasts a timing message every
   `TDMA_FRAME_MS` = 200 ms. The car syncs to it, sends a poll, and each beacon answers after its own delay (2 / 7 / 12 ms).
   The car turns the round-trip times into distances in cm.
2. It writes them as a MaUWB-style line, e.g.
   `AT+RANGE=tid:0,mask:07,seq:12,range:(152,310,228,0,0,0,0,0),ancid:(0,1,2,-1,-1,-1,-1,-1)`,
   so **Aaron's parser (`MauwbReport.h`) and Python tools read it unchanged**.
3. **Aaron's `handleReport`** applies the dashboard's distance calibration, then `estimatePosition()` (Position2D.h) gives x, y + RMS.
   Bad fits / missing beacons give a status instead (`insufficient_anchors`, `poor_fit`, `stale`, `stale_no_beacon_A0`).
4. **Barometer** (LPS22 on GPIO 21 SDA / 22 SCL, optional): Aaron's `BarometricFloor` gives floor + height.
5. **Wi-Fi** (`iot_link.h`): sends `POS,x,y,h,rms,OK,d1,d2,d3` (cm) to the laptop; receives beacon positions (`SETNODES`),
   calibration (`CALRANGE`) and height zero (`CMD,ZERO_H`) from the Developer view.

## 7. Things that must match (or positions are wrong)

| Thing | Rule |
|---|---|
| Units | cm everywhere (car sends cm; dashboard shows cm) |
| Origin | (0, 0) = bottom-left corner of the room, x → right, y ↑ up. Same for the tape measure |
| Beacon order | **N1 = A0, N2 = A1, N3 = A2**. Label the boxes. Swapped beacons = mirrored or wrong positions |
| Beacon positions | Developer view → Beacons → **Save & send to car** (chip must say *car matches*) |
| Timing | `TDMA_FRAME_MS` and `SLOT_DURATION_MS` identical in the beacon sketches and `car_uwb_wifi.ino` |
| Beacon A0 | must be powered: it's the timing master |
| Wi-Fi | car and laptop on the same 2.4 GHz hotspot; UDP ports 4210 (laptop→car) and 4220 (car→laptop) |

Full table: [SETUP_GUIDE.md](SETUP_GUIDE.md#what-must-be-the-same-in-real-life-the-code-and-the-dashboard).

---

## 8. For AI assistants (Claude Code, Copilot, Cursor, ChatGPT…)

If you're an AI helping someone run or change this project, these are the facts you need.

**Hardware**
- All 4 boards: **Makerfabs ESP32 UWB DW3000** (ESP32-WROVER-E + Qorvo DW3000 on SPI). **No STM32 / no AT-command firmware.**
  Do **not** upload Aaron's `arduino/mauwb_position` (from his repo) to them: it needs MaUWB AT-command firmware.
- DW3000 pins (from the library's `dw3000_board_config.h`): RST 27, IRQ 34, CS 4, SPI SCK 18 / MISO 19 / MOSI 23.
- Optional LPS22 barometer on the car: SDA 21, SCL 22, 3V3, GND.

**Build / upload with arduino-cli** (installed at `C:\Program Files\Arduino CLI\arduino-cli.exe` on Hridank's PC)
```powershell
arduino-cli core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
# DW3000 library: copy the Dw3000 folder from github.com/Makerfabs/Makerfabs-ESP32-UWB-DW3000 into <sketchbook>/libraries
arduino-cli config get directories.user                     # sketchbook folder (libraries/ is inside it)
arduino-cli compile --fqbn esp32:esp32:esp32 Team15-IoT/arduino/beacon_A0
arduino-cli compile --fqbn esp32:esp32:esp32 Team15-IoT/arduino/car_uwb_wifi
arduino-cli board list                                      # find the COM port
arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32 Team15-IoT/arduino/beacon_A0
arduino-cli monitor -p COM5 -c baudrate=115200
```
Known-good sizes (esp32 core 4.0.0): beacons ~23 % flash, car ~78 % flash, relay_test ~74 %.

**Run / test**
- Dashboard: `python Team15-IoT/bridge/bridge.py` (real) or `--sim` (fake car). Port 8765, or the next free one (it prints the URL).
  Views can be opened directly: `http://localhost:8765/#track`, `#dev`, `#lab`.
- Aaron's tests: see section 5. Run them after touching his files or `simulation.js` / `app.js`.
- Simulator view serves `bridge/lab.html` (Aaron's built `index.html` with the 3-beacon car model as default).
  To update it: change his simulator, `npm run build` in his repo, copy `index.html` over `bridge/lab.html`.

**Invariants. Don't break these**
- Units are **cm** on the car and in messages; the bridge stores **mm** internally and the dashboard converts.
- Beacon IDs 0xA0/0xA1/0xA2 ↔ `ANCHOR_IDS {0,1,2}` ↔ dashboard N1/N2/N3. Order matters.
- `TDMA_FRAME_MS` / `SLOT_DURATION_MS` must be equal in `uwb_beacon.ino`, `beacon_A*.ino` and `car_uwb_wifi.ino`.
  (`beacon_A*` are generated copies of `uwb_beacon.ino` with `ANCHOR_ID` preset: change the template, then regenerate all three.)
- Keep Aaron's headers (`Position2D.h`, `MauwbReport.h`, `BarometricFloor.h`, `BuildingFloors.h`, `Lps22Pressure.h`) identical to his repo,
  Car-specific changes go in `car_uwb_wifi.ino`, marked `[T15]` / `[IoT]` / `[MF]`.
- Message formats are in `MESSAGE_FORMAT.md`. If you add one, handle it in `bridge.py` (`car_line`) and `iot_link.h` (`iotHandleSetup`).
- Never commit real Wi-Fi passwords from `arduino_secrets.h`.

**Where to change things**
| Want to… | Edit |
|---|---|
| Starting beacon layout / car antenna height | `car_uwb_wifi.ino` → `ANCHORS`, `TAG_HEIGHT_CM` (or set beacons live in the Developer view) |
| Floor heights for the barometer | `car_uwb_wifi/BuildingFloors.h` |
| Update rate | `TDMA_FRAME_MS` in all beacon sketches + car (keep ≥ ~60 ms with 3 beacons) |
| Add beacon A3 | copy `uwb_beacon` with `ANCHOR_ID 0xA3`, raise `NUM_ANCHORS` in the car, extend `ANCHOR_IDS`/`ANCHORS` (solver handles 3; more needs Position2D changes) |
| Dashboard look / views | `bridge/dashboard.html` (colours = Aaron's CSS variables at the top) |
| Alerts, logging, calibration math | `bridge/bridge.py` |

**Common failures**: `stale_no_beacon_A0` = A0 off/out of range or timing constants differ · `mask` not `07` = a beacon is missing
(`03` no A2, `05` no A1, `06` no A0) · `IDLE FAILED` = wrong board selected · car never says `laptop found` = different hotspot or
Windows firewall blocking Python. More in [SETUP_GUIDE.md](SETUP_GUIDE.md#troubleshooting).

---

## 9. Problems we already hit (and the fixes)

| What you see | What it means | Fix |
|---|---|---|
| Upload: `cannot execute upload tool ... esptool_py\5.1.0/esptool.exe: The system cannot find the path specified` | The IDE wants a different esptool version than the one installed | Boards Manager: remove + reinstall **esp32 by Espressif**. Or unzip `%LOCALAPPDATA%\Arduino15\staging\packages\esptool-v5.1.0-windows-amd64.zip` (the contents of its `esptool-windows-amd64` folder) into `%LOCALAPPDATA%\Arduino15\packages\esp32\tools\esptool_py\5.1.0\` |
| Compile: hundreds of `ld.exe ... core.a ... bad reloc symbol index` / `unsupported binding` lines | Arduino's build cache got corrupted (usually two compiles at once, e.g. IDE + arduino-cli) | Close other builds, delete `%LOCALAPPDATA%\arduino\sketches\<folder of that sketch>` (and the newest `%LOCALAPPDATA%\arduino\cores\<id>` made by the failed build), compile again. The first build after that takes a few minutes |
| Serial Monitor prints only `TX Frame Sent` every 0.5 s | The board still runs a Makerfabs demo (`ex_01a_simple_tx`), not our code | Upload `car_uwb_wifi` (car) or `beacon_A0/1/2` (beacons) to it |
| `Access to the port 'COMx' is denied` | Another program has the port open (usually the IDE's Serial Monitor) | Close that Serial Monitor / program, then retry |
| `Could not open COMx ... doesn't exist` | Board unplugged or it got a new COM number | Re-plug, check **Tools → Port** (or `arduino-cli board list`) |
| Upload hangs at `Connecting...` | Board didn't enter download mode | Hold **FLASH/BOOT**, tap **RST**, release, upload again. Try another USB-C cable (some are charge-only) |
| Car prints `stale_no_beacon_A0` | Car isn't receiving beacon A0's timing signal | Power A0 (it's the timing master); same `TDMA_FRAME_MS` in every sketch |
| Car: `mask:01` / `03` / `05` / `06` | Only some beacons answered | `01` only A0 heard (A1, A2 off), `03` no A2, `05` no A1, `06` no A0. A position needs all 3 (`07`) |
| Dashboard moves a car although nothing is on | The bridge was started with `--sim` (purple **Simulation** chip) | Stop it (Ctrl+C) and run `python bridge.py` without `--sim` |
