/* Team 15 CAR sketch for the Makerfabs ESP32 UWB DW3000 board (red board, ESP32-WROVER-E + DW3000).
 * ---------------------------------------------------------------------------------------------------
 *   [MF]    UWB ranging = Makerfabs' "Multi Anchor + Multi Tag" TAG example (radio code unchanged).
 *           The car polls beacons A0, A1, A2 and measures its distance to each.
 *   [Aaron] Each set of 3 distances goes through Aaron's code unchanged: MauwbReport.h parser,
 *           Position2D.h least squares (x, y), BarometricFloor.h / Lps22Pressure.h floor + height.
 *           To reuse his parser, the distances are written as a MaUWB-style line:
 *             AT+RANGE=tid:0,mask:07,seq:12,range:(152,310,228,0,0,0,0,0),ancid:(0,1,2,-1,-1,-1,-1,-1)
 *           so his Python tools (mauwb_serial.py track --port COMx) also work on this board's USB output.
 *   [IoT]   Sends the position over Wi-Fi to bridge.py; takes beacon positions / range calibration /
 *           height zero from the dashboard's Setup tab. Dashboard N1, N2, N3 = beacons A0, A1, A2.
 *
 * Board: Tools -> Board -> esp32 -> ESP32 Dev Module.  Serial Monitor 115200, "Both NL & CR".
 * Needs the DW3000 library (see SETUP_GUIDE.md). Put the hotspot name/password in arduino_secrets.h.
 */
#include <Arduino.h>
#include "dw3000.h"                // [MF] Makerfabs/NConcepts DW3000 library
#include "Position2D.h"            // [Aaron]
#include "MauwbReport.h"           // [Aaron]
#include "BarometricFloor.h"       // [Aaron]
#include "BuildingFloors.h"        // [Aaron]
#include "Lps22Pressure.h"         // [Aaron]
#define IOT_ECHO 0                 // [IoT] keep USB serial output clean for Aaron's Python tools
#include "arduino_secrets.h"       // [IoT] SECRET_SSID / SECRET_PASS
#include "iot_link.h"              // [IoT] Wi-Fi link to the laptop dashboard

constexpr unsigned long USB_BAUD = 115200;

// ---------------------------------------------------------------- [Aaron] layout + limits (cm)
// Starting anchor positions, in centimeters. The dashboard's Setup tab can replace x, y over Wi-Fi; z stays.
constexpr int ANCHOR_IDS[3] = {0, 1, 2};                      // beacon A0, A1, A2
Anchor ANCHORS[3] = {{0, 0, 0}, {400, 0, 0}, {0, 300, 0}};   // [IoT] not const: the dashboard can update x, y
constexpr int CAR_TAG_ID = 0;
constexpr double TAG_HEIGHT_CM = 0;
constexpr double MAX_RANGE_CM = 10000;
constexpr double MAX_RMS_ERROR_CM = 30.0;
constexpr unsigned long STALE_MS = 2000;

// LPS22HB/HH barometer on I2C. GPIO21 = SDA, GPIO22 = SCL (free on this board; the DW3000 uses 4/18/19/23/27/34).
constexpr int BARO_SDA_PIN = 21;
constexpr int BARO_SCL_PIN = 22;
constexpr char FIRMWARE_VERSION[] = "uwb-floor-2-dw3000";
constexpr bool AUTO_CALIBRATE_ON_BOOT = false;
constexpr int KNOWN_BOOT_FLOOR = 1;  // Used on boot if the above is true, and for the dashboard's "Zero height".
constexpr bool USE_FLOOR_HEIGHT_FOR_UWB = false;
constexpr double ANTENNA_ABOVE_FLOOR_CM = 0.0;
FloorSettings FLOOR_SETTINGS;
BarometricFloor floorTracker(BUILDING_FLOORS, FLOOR_COUNT, FLOOR_SETTINGS);
Lps22Pressure barometer;
bool barometerReady = false;
unsigned long lastBaroPollMs = 0, lastBaroPrintMs = 0, lastBaroSampleMs = 0, lastProbeMs = 0;

static_assert(ANCHOR_IDS[0] != ANCHOR_IDS[1] && ANCHOR_IDS[0] != ANCHOR_IDS[2] &&
              ANCHOR_IDS[1] != ANCHOR_IDS[2], "Anchor IDs must be distinct");

bool staleReported = false;
unsigned long lastReportMs = 0;
int lastSequence = -1;
char commandBuffer[160];
size_t commandLength = 0;
bool commandOverflow = false;

// ---------------------------------------------------------------- [MF] UWB tag settings
#define TAG_ID              CAR_TAG_ID
#define NET_PAN_ID          0xDECA
#define MAX_ANCHORS         8
#define NUM_ANCHORS         3        // [T15] we have 3 beacons (Makerfabs: 8). Faster: no waiting for absent ones.
#define MASTER_ANCHOR_ID    0xA0

#define FUNC_POLL           0xE0
#define FUNC_RESPONSE       0xE1
#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3

// [T15] MUST match uwb_beacon.ino. Makerfabs uses 1400 ms (8 cars); one car -> 200 ms = ~4 fixes/s.
#define TDMA_FRAME_MS       200
#define SLOT_DURATION_MS    150
#define BEACON_GUARD_MS     20
#define BEACON_TIMEOUT_MS   (TDMA_FRAME_MS * 3)

const uint32_t anchor_delays[MAX_ANCHORS] = {
    2000, 7000, 12000, 17000, 22000, 27000, 32000, 37000
};

const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

static uint8_t tx_poll_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_POLL, 0, 0
};

static uint8_t tx_report_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_REPORT,
    0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

#define REPORT_MASK_IDX     10
#define REPORT_RANGE_IDX    11
#define BEACON_SEQ_IDX      10
#define BEACON_FRAME_IDX    11
#define BEACON_SLOT_IDX     13
#define RX_BUF_LEN          32

static uint8_t  rx_buffer[RX_BUF_LEN];
static int16_t  ranges_cm[MAX_ANCHORS];
static uint8_t  response_mask;
static uint8_t  responded_anchor_ids[MAX_ANCHORS];
static uint8_t  sequence_number = 0;
static uint32_t status_reg = 0;
static uint32_t synced_epoch_ms = 0;
static uint32_t last_beacon_ms = 0;
static uint8_t  last_beacon_sequence = 0;
static bool     is_time_synced = false;
static bool     is_slot_completed = false;
static bool     uwbReady = false;          // [T15]

extern dwt_txconfig_t txconfig_options;

static inline int get_anchor_index(uint16_t anchor_id) {
  if (anchor_id >= 0xA0 && anchor_id < 0xA0 + NUM_ANCHORS) return anchor_id - 0xA0;
  return -1;
}
static inline uint16_t read_u16_le(const uint8_t *data) { return (uint16_t)data[0] | ((uint16_t)data[1] << 8); }
static inline void write_u16_le(uint8_t *data, uint16_t value) { data[0] = (uint8_t)value; data[1] = (uint8_t)(value >> 8); }

// ---------------------------------------------------------------- [Aaron] output helpers (unchanged)
void printFloorFields(unsigned long now) {
  const FloorReading floor = floorTracker.reading(now);
  Serial.printf(",\"floor_status\":\"%s\",\"floor\":", floor.status);
  if (floor.floorKnown) Serial.print(floor.floor);
  else Serial.print("null");
  Serial.print(",\"baro_relative_height_cm\":");
  if (floor.hasHeight) Serial.print(floor.relativeHeightCm, 3);
  else Serial.print("null");
  Serial.print(",\"baro_building_height_cm\":");
  if (floor.hasHeight) Serial.print(floor.buildingHeightCm, 3);
  else Serial.print("null");
  Serial.print(",\"baro_reference_floor\":");
  if (floor.referenceKnown) Serial.print(floor.referenceFloor);
  else Serial.print("null");
  Serial.print(",\"baro_reference_elevation_cm\":");
  if (floor.referenceKnown) Serial.print(floor.referenceElevationCm, 3);
  else Serial.print("null");
  Serial.print(",\"pressure_pa\":");
  if (floor.pressurePa >= 26000 && floor.pressurePa <= 126000) Serial.print(floor.pressurePa, 2);
  else Serial.print("null");
}

void printBarometer() {
  Serial.printf("{\"type\":\"barometer\",\"tag_id\":%d,\"uptime_ms\":%lu", CAR_TAG_ID, millis());
  printFloorFields(millis());
  Serial.println("}");
}

void printFloorMap() {
  Serial.printf("{\"type\":\"floor_map\",\"firmware\":\"%s\",\"length_unit\":\"cm\","
                "\"floor_tolerance_cm\":%.1f,\"hysteresis_cm\":%.1f,\"confirm_ms\":%lu,\"floors\":[",
                FIRMWARE_VERSION, FLOOR_SETTINGS.floorToleranceCm, FLOOR_SETTINGS.hysteresisCm,
                static_cast<unsigned long>(FLOOR_SETTINGS.confirmMs));
  for (size_t i = 0; i < FLOOR_COUNT; ++i) {
    if (i) Serial.print(',');
    Serial.printf("{\"floor\":%d,\"elevation_cm\":%.1f}",
                  BUILDING_FLOORS[i].label, BUILDING_FLOORS[i].elevationCm);
  }
  Serial.println("]}");
}

void handleCommand(const char *command) {
  if (strncmp(command, "CAL_FLOOR", 9) == 0) {
    int label;
    char extra;
    if (sscanf(command, "CAL_FLOOR %d %c", &label, &extra) == 1 &&
        floorTracker.startCalibration(label)) {
      Serial.println("# Floor calibration started. Keep sensor still on the named floor for at least 3 seconds.");
    } else Serial.println("# Invalid CAL_FLOOR command or floor label/configuration.");
  } else if (strcmp(command, "FLOOR_STATUS") == 0) {
    printBarometer();
  } else if (strcmp(command, "FLOOR_MAP") == 0) {
    printFloorMap();
  } else {
    Serial.println("# Unknown command. Use CAL_FLOOR <n>, FLOOR_STATUS or FLOOR_MAP.");   // [T15] no AT firmware on this board
  }
}

void readHostCommands() {
  for (int i = 0; i < 256 && Serial.available(); ++i) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (commandOverflow) Serial.println("# Dropped oversized command");
      else if (commandLength) {
        commandBuffer[commandLength] = '\0';
        handleCommand(commandBuffer);
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (!commandOverflow) {
      if (commandLength < sizeof(commandBuffer) - 1) commandBuffer[commandLength++] = c;
      else { commandOverflow = true; commandLength = 0; }
    }
  }
}

void pollBarometer() {
  const unsigned long now = millis();
  if ((!barometerReady || uint32_t(now - lastBaroSampleMs) > 3000) &&
      uint32_t(now - lastProbeMs) >= 5000) {
    lastProbeMs = now;
    barometerReady = barometer.begin(Wire);
  }
  if (barometerReady && uint32_t(now - lastBaroPollMs) >= 50) {
    lastBaroPollMs = now;
    double pressurePa;
    if (barometer.readPressurePa(pressurePa) && floorTracker.update(pressurePa, now))
      lastBaroSampleMs = now;
  }
  if (uint32_t(now - lastBaroPrintMs) >= 500) {
    lastBaroPrintMs = now;
    printBarometer();
  }
}

// [IoT] building height from the barometer (cm), or IOT_NONE if not known yet
float iotHeightCm() {
  const FloorReading floor = floorTracker.reading(millis());
  return floor.hasHeight ? float(floor.buildingHeightCm) : IOT_NONE;
}

void printStatus(const char *status) {
  Serial.printf("{\"type\":\"position\",\"status\":\"%s\",\"tag_id\":%d", status, CAR_TAG_ID);
  printFloorFields(millis());
  Serial.println("}");
  sendPosition(IOT_NONE, IOT_NONE, iotHeightCm(), IOT_NONE, "NOFIX", nullptr, 0);   // [IoT] tell the dashboard: no fix
}

// [IoT] commands from the dashboard (Ping, Stop, Go to ...). No motors in this sketch, so just log them.
void onDashboardCommand(char *line) {
  Serial.print("# [from dashboard] ");
  Serial.println(line);
}

// [Aaron] one range report -> position (unchanged apart from the [IoT] lines)
void handleReport(const char *line) {
  if (strncmp(line, "AT+RANGE=", 9) != 0) return;
  UwbRangeReport report;
  if (!parseMauwbReport(line, report)) {
    Serial.println("# Unsupported/incomplete range report");
    return;
  }
  if (report.tagId != CAR_TAG_ID || report.sequence == lastSequence) return;
  lastSequence = report.sequence;
  lastReportMs = millis();
  staleReported = false;
  double distances[3];
  for (int i = 0; i < 3; ++i) {
    int slot = -1;
    for (int j = 0; j < 8; ++j) {
      if ((report.mask & (1U << j)) && report.anchorIds[j] == ANCHOR_IDS[i]) slot = j;
    }
    if (slot < 0 || report.centimeters[slot] <= 0) {
      printStatus("insufficient_anchors");
      return;
    }
    distances[i] = double(report.centimeters[slot]);
    if (distances[i] > MAX_RANGE_CM) { printStatus("invalid_ranges"); return; }
  }
  // [IoT] keep the raw ranges for the dashboard, solve with the dashboard's calibration + beacon positions
  float rawCm[3];
  for (int i = 0; i < 3; ++i) {
    rawCm[i] = float(distances[i]);
    distances[i] = iotCorrect(i, float(distances[i]));
    if (iotBeaconCount >= 3) { ANCHORS[i].x = iotBeacons[2 * i]; ANCHORS[i].y = iotBeacons[2 * i + 1]; }
  }
  double tagHeightCm = TAG_HEIGHT_CM;
  if (USE_FLOOR_HEIGHT_FOR_UWB) {
    const FloorReading floor = floorTracker.reading(millis());
    if (!floor.floorKnown) { printStatus("floor_unavailable"); return; }
    for (size_t i = 0; i < FLOOR_COUNT; ++i) {
      if (BUILDING_FLOORS[i].label == floor.floor)
        tagHeightCm = BUILDING_FLOORS[i].elevationCm + ANTENNA_ABOVE_FLOOR_CM;
    }
  }
  Position position;
  if (!estimatePosition(ANCHORS, distances, tagHeightCm, position)) {
    printStatus("invalid_ranges_or_layout");
  } else if (position.rms > MAX_RMS_ERROR_CM) {
    printStatus("poor_fit");
  } else {
    Serial.printf("{\"type\":\"position\",\"status\":\"ok\",\"tag_id\":%d,\"sequence\":%d,"
                  "\"x_cm\":%.6f,\"y_cm\":%.6f,\"z_cm\":%.6f,\"rms_error_cm\":%.6f",
                  report.tagId, report.sequence, position.x, position.y, tagHeightCm, position.rms);
    printFloorFields(millis());
    Serial.println("}");
    sendPosition(float(position.x), float(position.y), iotHeightCm(), float(position.rms), "OK", rawCm, 3);   // [IoT]
  }
}

// ---------------------------------------------------------------- [MF] UWB tag (Makerfabs example)
// Receive A0 Beacon and synchronize the local TDMA epoch.
static void listen_for_beacon(uint16_t timeout_ms) {
  dwt_setrxtimeout(timeout_ms * 1000UL);
  dwt_rxenable(DWT_START_RX_IMMEDIATE);
  while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
           (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
  }
  if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    uint16_t data_len = frame_len - FCS_LEN;
    if (data_len <= sizeof(rx_buffer) && data_len >= BEACON_SLOT_IDX + 2) {
      dwt_readrxdata(rx_buffer, data_len, 0);
      uint16_t rx_pan_id = read_u16_le(&rx_buffer[3]);
      uint16_t rx_src = read_u16_le(&rx_buffer[7]);
      uint8_t function_code = rx_buffer[9];
      if (rx_pan_id == NET_PAN_ID && rx_src == MASTER_ANCHOR_ID && function_code == FUNC_BEACON) {
        uint16_t beacon_frame_ms = read_u16_le(&rx_buffer[BEACON_FRAME_IDX]);
        uint16_t beacon_slot_ms = read_u16_le(&rx_buffer[BEACON_SLOT_IDX]);
        if (beacon_frame_ms == TDMA_FRAME_MS && beacon_slot_ms == SLOT_DURATION_MS) {
          synced_epoch_ms = millis();
          last_beacon_ms = synced_epoch_ms;
          last_beacon_sequence = rx_buffer[BEACON_SEQ_IDX];
          is_time_synced = true;
          is_slot_completed = false;
        }
      }
    }
  } else {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
  }
}

// Handle a received Anchor Response frame.
static void handle_response_frame(uint32_t poll_tx_ts_32) {
  uint32_t resp_rx_ts_32 = dwt_readrxtimestamplo32();
  int32_t raw_clock_offset = dwt_readclockoffset();
  if (raw_clock_offset & 0x00000400) raw_clock_offset |= 0xFFFFF800;
  float clock_offset = ((float)raw_clock_offset) / (uint32_t)(1 << 26);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
  uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
  uint16_t data_len = frame_len - FCS_LEN;
  if (data_len > sizeof(rx_buffer) || data_len == 0) return;
  dwt_readrxdata(rx_buffer, data_len, 0);
  if (rx_buffer[9] != FUNC_RESPONSE) return;
  if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID || read_u16_le(&rx_buffer[5]) != TAG_ID) return;
  int anchor_idx = get_anchor_index(read_u16_le(&rx_buffer[7]));
  if (anchor_idx < 0) return;
  uint32_t anchor_rx_ts;
  uint32_t anchor_tx_ts;
  resp_msg_get_ts(&rx_buffer[10], &anchor_rx_ts);
  resp_msg_get_ts(&rx_buffer[14], &anchor_tx_ts);
  uint32_t round_trip_time_32 = resp_rx_ts_32 - poll_tx_ts_32;
  uint32_t reply_delay_time_32 = anchor_tx_ts - anchor_rx_ts;
  double round_trip_time = (double)round_trip_time_32;
  double reply_delay_time = (double)reply_delay_time_32;
  if ((anchor_delays[anchor_idx] * 63898ULL) > 4294967295ULL) {
    round_trip_time += 4294967296.0;
    reply_delay_time += 4294967296.0;
  }
  double time_of_flight = ((round_trip_time - reply_delay_time * (1.0 - clock_offset)) / 2.0) * DWT_TIME_UNITS;
  int16_t distance_cm = (int16_t)(time_of_flight * SPEED_OF_LIGHT * 100 + 0.5);
  if (distance_cm < 0) distance_cm = 0;
  ranges_cm[anchor_idx] = distance_cm;
  responded_anchor_ids[anchor_idx] = (uint8_t)anchor_idx;
  response_mask |= (1 << anchor_idx);
}

// Broadcast the distances so any beacon's Serial Monitor can show them too.
static void send_report() {
  tx_report_msg[REPORT_MASK_IDX] = response_mask;
  for (int i = 0; i < MAX_ANCHORS; i++) write_u16_le(&tx_report_msg[REPORT_RANGE_IDX + i * 2], (uint16_t)ranges_cm[i]);
  tx_report_msg[2] = tx_poll_msg[2];
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  dwt_writetxdata(sizeof(tx_report_msg), tx_report_msg, 0);
  dwt_writetxfctrl(sizeof(tx_report_msg), 0, 0);
  dwt_starttx(DWT_START_TX_IMMEDIATE);
  uint32_t report_tx_start_time = millis();
  while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
    if (millis() - report_tx_start_time > 50) break;
  }
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

// [T15] Write the distances as a MaUWB-style AT+RANGE line, print it (raw protocol, like Aaron's sketch)
// and hand it to Aaron's handleReport(). Ranges and IDs are in slots 0-7 = beacons A0-A7.
static void report_to_aaron() {
  char line[160];
  int n = snprintf(line, sizeof(line), "AT+RANGE=tid:%d,mask:%02X,seq:%u,range:(",
                   TAG_ID, response_mask, (unsigned)tx_poll_msg[2]);
  for (int i = 0; i < MAX_ANCHORS && n < (int)sizeof(line); i++)
    n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", (int)ranges_cm[i]);
  if (n < (int)sizeof(line)) n += snprintf(line + n, sizeof(line) - n, "),ancid:(");
  for (int i = 0; i < MAX_ANCHORS && n < (int)sizeof(line); i++)
    n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", responded_anchor_ids[i] != 0xFF ? i : -1);
  if (n < (int)sizeof(line)) snprintf(line + n, sizeof(line) - n, ")");
  Serial.println(line);
  handleReport(line);
}

// Run one ranging cycle: send Poll, receive Anchor Responses, then send Report.
void perform_ranging() {
  for (int i = 0; i < MAX_ANCHORS; i++) { ranges_cm[i] = 0; responded_anchor_ids[i] = 0xFF; }
  response_mask = 0;
  dwt_setrxaftertxdelay(100);
  dwt_setrxtimeout(anchor_delays[0] + 2000);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
  tx_poll_msg[2] = sequence_number;
  dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
  dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 0);
  dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);
  sequence_number++;
  while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
           (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
  }
  uint32_t poll_tx_ts_32 = dwt_readtxtimestamplo32();
  if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) handle_response_frame(poll_tx_ts_32);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
  uint32_t previous_delay = anchor_delays[0];
  for (int i = 1; i < NUM_ANCHORS; i++) {
    uint32_t timeout = (anchor_delays[i] - previous_delay) + 2000;
    dwt_setrxtimeout(timeout);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
    }
    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) handle_response_frame(poll_tx_ts_32);
    else dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    previous_delay = anchor_delays[i];
  }
  send_report();
  report_to_aaron();          // [T15] instead of Makerfabs' print_ranging_result()
}

// [T15] Makerfabs' tag loop(), as a function: sync to A0, then range once in our time slot.
void uwbStep() {
  if (!is_time_synced) {
    listen_for_beacon(100);   // [T15] 100 ms (Makerfabs: 200) so Wi-Fi keeps getting time
    return;
  }
  uint32_t now_ms = millis();
  if (now_ms - last_beacon_ms > BEACON_TIMEOUT_MS) {
    is_time_synced = false;
    is_slot_completed = false;
    return;
  }
  uint32_t elapsed_ms = millis() - synced_epoch_ms;
  uint32_t frame_offset_ms = elapsed_ms % TDMA_FRAME_MS;
  uint32_t slot_start_ms = BEACON_GUARD_MS + TAG_ID * SLOT_DURATION_MS;
  uint32_t slot_end_ms = slot_start_ms + SLOT_DURATION_MS;
  if (frame_offset_ms >= slot_start_ms && frame_offset_ms < slot_end_ms && !is_slot_completed) {
    perform_ranging();
    is_slot_completed = true;
  }
  if (frame_offset_ms < slot_start_ms || frame_offset_ms >= slot_end_ms) is_slot_completed = false;
}

bool uwbBegin() {
  tx_poll_msg[3] = (uint8_t)(NET_PAN_ID);
  tx_poll_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
  tx_poll_msg[7] = (uint8_t)(TAG_ID);
  tx_poll_msg[8] = (uint8_t)(TAG_ID >> 8);
  tx_report_msg[3] = (uint8_t)(NET_PAN_ID);
  tx_report_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
  tx_report_msg[7] = (uint8_t)(TAG_ID);
  tx_report_msg[8] = (uint8_t)(TAG_ID >> 8);
  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);
  delay(2);
  dwt_softreset();
  delay(2);
  if (!dwt_checkidlerc()) { Serial.println("# UWB: IDLE FAILED (DW3000 not answering)"); return false; }
  if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) { Serial.println("# UWB: INIT FAILED"); return false; }
  dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
  if (dwt_configure(&config)) { Serial.println("# UWB: CONFIG FAILED"); return false; }
  dwt_configuretxrf(&txconfig_options);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);
  dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
  for (int i = 0; i < MAX_ANCHORS; i++) { ranges_cm[i] = 0; responded_anchor_ids[i] = 0xFF; }
  return true;
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(USB_BAUD);
  delay(200);
  Wire.begin(BARO_SDA_PIN, BARO_SCL_PIN);
  Wire.setTimeOut(25);
  barometerReady = barometer.begin(Wire);
  lastBaroSampleMs = lastProbeMs = millis();
  Serial.println(barometerReady ? "# LPS22 detected." : "# LPS22 unavailable. Check I2C wiring/model; retrying every 5 seconds.");
  if (AUTO_CALIBRATE_ON_BOOT) floorTracker.startCalibration(KNOWN_BOOT_FLOOR);

  uwbReady = uwbBegin();                                                      // [MF]
  Serial.println(uwbReady ? "# UWB radio OK. Waiting for beacon A0's timing signal..."
                          : "# UWB radio FAILED. Positions disabled; Wi-Fi still runs.");
  lastReportMs = millis();
  Serial.println("# Car localization ready. Commands: CAL_FLOOR <label>, FLOOR_STATUS, FLOOR_MAP.");
  printFloorMap();

  // [IoT] start with the surveyed anchor x, y (the dashboard can replace them), then join Wi-Fi
  float xy[6];
  for (int i = 0; i < 3; ++i) { xy[2 * i] = float(ANCHORS[i].x); xy[2 * i + 1] = float(ANCHORS[i].y); }
  iotSetBeacons(xy, 3);
  iotBegin(SECRET_SSID, SECRET_PASS, onDashboardCommand);
}

void loop() {
  iotLoop();                                                     // [IoT] Wi-Fi + dashboard messages
  if (iotZeroRequested) {                                        // [IoT] dashboard "Zero height here"
    if (floorTracker.startCalibration(KNOWN_BOOT_FLOOR))         //       = calibrate on KNOWN_BOOT_FLOOR
      Serial.println("# [dashboard] Floor calibration started. Keep the car still for 3 seconds.");
    iotConfirmZero();
  }
  readHostCommands();
  pollBarometer();
  if (uwbReady) uwbStep();                                       // [MF] ranging -> report_to_aaron() -> position
  if (millis() - lastReportMs > STALE_MS && !staleReported) {
    printStatus(is_time_synced ? "stale" : "stale_no_beacon_A0");   // [T15] say why
    staleReported = true;
  }
  delay(1);
}
