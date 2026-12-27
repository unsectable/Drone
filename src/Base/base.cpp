/*
  UMUAS animal tracker - base station (text packet version)
  XIAO ESP32S3 + Wio-SX1262 on USB-C. Receives tracker packets and prints them over USB serial.

  Tracker packet (plain text, 6 comma-separated fields):
    node,fix,lat,lon,time,ref
    fix: 1 = GPS fix, 2 = position estimated by the tracker's filter (GPS lost), 0 = none

  Output (115200 baud):
    - one CSV row per packet: the 5 tracker fields, then rssi_dbm,snr_db
    - a status line per packet, starting with "#" so a CSV reader can skip it

  Set HAVE_REF_POINT to 1 and enter a surveyed position to get live error statistics
  (CEP, R95, % within 5 m) while the tracker sits on that point. Only packets with
  fix=1 are counted.

  Library: RadioLib.  Board: XIAO_ESP32S3, Tools > USB CDC On Boot = Enabled
*/

#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>
#include <RadioLib.h>
#include <queue>

// ============================ CONFIG ============================
// LoRa - must match tracker.ino
#define LORA_FREQ_MHZ      915.0
#define LORA_BW_KHZ        125.0
#define LORA_SF            9
#define LORA_CR            5
#define LORA_SYNC_WORD     0x12
#define LORA_POWER_DBM     14
#define LORA_PREAMBLE      8
#define LORA_TCXO_V        1.8

#define LORA_CS            41
#define LORA_DIO1          39
#define LORA_RST           42
#define LORA_BUSY          40
#define LORA_RXEN          38

#define PRINT_STATUS       1        // 0 = CSV rows only

// Accuracy test against a known point (e.g. a geodetic survey marker)
#define HAVE_REF_POINT     0
#define REF_LAT            49.8080000
#define REF_LON            -97.1330000
// ================================================================

#define NUM_FIELDS   6      // fields in the tracker packet
#define ARQ_SIZE 1000
#define MAX_TRIES 5



SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);

std::queue<uint16_t> missing; // track missing packets
int expected = -1;   // next new packet number (-1 = none heard yet)
int tries = 0;

// ---------------------------------------------------------------- reference point stats
#if HAVE_REF_POINT
#define ERR_MAX 4000
float errs[ERR_MAX];
uint32_t errN = 0;

static float distToRef(double lat, double lon) {
  const double mLat = 111132.92 - 559.82 * cos(2 * REF_LAT * DEG_TO_RAD);
  const double mLon = 111412.84 * cos(REF_LAT * DEG_TO_RAD);
  double dn = (lat - REF_LAT) * mLat, de = (lon - REF_LON) * mLon;
  return (float)sqrt(dn * dn + de * de);
}

static int cmpFloat(const void *a, const void *b) {
  float x = *(const float *)a, y = *(const float *)b;
  return (x > y) - (x < y);
}

static void printRefStats() {
  if (errN == 0) return;
  uint32_t n = errN < ERR_MAX ? errN : ERR_MAX;
  static float tmp[ERR_MAX];
  memcpy(tmp, errs, n * sizeof(float));
  qsort(tmp, n, sizeof(float), cmpFloat);
  uint32_t in5 = 0;
  for (uint32_t i = 0; i < n; i++) if (tmp[i] <= 5.0f) in5++;
  Serial.printf("# REF n=%lu  CEP=%.2f m  R95=%.2f m  max=%.2f m  within 5 m: %.1f%%\n",
                (unsigned long)n, tmp[n / 2], tmp[(uint32_t)(0.95f * (n - 1))], tmp[n - 1],
                100.0f * in5 / n);
}
#endif


// ---------------------------------------------------------------- radio
volatile bool rxFlag = false;
void IRAM_ATTR onRx() { rxFlag = true; }

uint32_t pktCount = 0, pktBad = 0;

void initRadio() {
  SPI.begin(SCK, MISO, MOSI);
  radio.setRfSwitchPins(LORA_RXEN, RADIOLIB_NC);
  int16_t st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                           LORA_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("# LORA begin with TCXO failed (%d), trying crystal\n", st);
    st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                     LORA_POWER_DBM, LORA_PREAMBLE, 0.0);
  }
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("# LORA init failed (%d). Halting.\n", st);
    while (true) delay(1000);
  }
  radio.setDio2AsRfSwitch(true);
  radio.setCurrentLimit(140.0);
  radio.setCRC(2);
  radio.setPacketReceivedAction(onRx);
  st = radio.startReceive();
  Serial.printf("# LORA listening on %.1f MHz SF%d BW%.0f (%d)\n", LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, st);
}

// Ask the tracker to resend the oldest missing packet
void askForMissing() {
  if (!missing.empty() && tries >= MAX_TRIES) {   // give up on it
    Serial.printf("gave up on ref %u\n", missing.front());
    missing.pop();
    tries = 0;
  }
  if (missing.empty()) return;

  char req[16];
  int len = snprintf(req, sizeof(req), "R,%u", missing.front());
  delay(30); // let the tracker start listening

  int16_t status = radio.transmit((uint8_t *)req, len);
  rxFlag = false; // our own send set it off

  if (status == RADIOLIB_ERR_NONE) {
    tries++;
  } else {
    Serial.printf("# request failed (%d)\n", status);
  }
}

void trackRef(int ref) {
  if (!missing.empty() && ref == missing.front()) {   // one we asked for
    missing.pop();
    tries = 0;
    return;
  }



  // establish the initial expected reference.
  if (expected < 0) {
    expected = (ref + 1) % ARQ_SIZE;
    return;
  }

  while (expected != ref) {          // queue skipped numbers
    missing.push(expected);
    expected = (expected + 1) % ARQ_SIZE;
  }
  expected = (ref + 1) % ARQ_SIZE;
  askForMissing();
}


// ---------------------------------------------------------------- packet handling
void handlePacket(const uint8_t *buf, size_t len, float rssi, float snr) {
  char line[256];
  if (len >= sizeof(line)) len = sizeof(line) - 1;
  memcpy(line, buf, len);
  line[len] = '\0';

  // Sanity check: printable text with the right number of fields
  int commas = 0;
  bool printable = true;
  for (size_t i = 0; i < len; i++) {
    if (line[i] == ',') commas++;
    else if (line[i] < 32 || line[i] > 126) printable = false;
  }
  if (!printable || commas != NUM_FIELDS - 1) {
    pktBad++;
#if PRINT_STATUS
    Serial.printf("# ignored %u-byte packet (not a tracker text packet)\n", (unsigned)len);
#endif
    return;
  }

  // Split a copy into fields
  char copy[256];
  memcpy(copy, line, len + 1);
  char *f[NUM_FIELDS];
  int n = 0;
  char *save = nullptr;
  for (char *tok = strtok_r(copy, ",", &save); tok && n < NUM_FIELDS; tok = strtok_r(nullptr, ",", &save)) {
    f[n++] = tok;
  }
  if (n != NUM_FIELDS) {
    pktBad++;
#if PRINT_STATUS
    Serial.printf("# ignored packet with empty fields (%d of %d)\n", n, NUM_FIELDS);
#endif
    return;
  }

  // Check the reference number is a number, and in range
  for (char *c = f[5]; *c; c++) {
    if (!isdigit(*c)) {
      pktBad++; 
      return; 
    }
  }

  int ref = atoi(f[5]);

  if (ref < 0 || ref >= ARQ_SIZE) { 
    pktBad++;
    return;
  }

  pktCount++;

  const char *node = f[0];
  int fix = atoi(f[1]);      // 0 = none, 1 = GPS, 2 = estimated
  double lat = atof(f[2]);
  double lon = atof(f[3]);
  const char *utc = f[4];


  trackRef(ref); // Handle checking for gaps in reference numbers

  // CSV row: the tracker's fields as sent, plus signal quality
  Serial.printf("%s,%.1f,%.1f\n", line, rssi, snr);

#if HAVE_REF_POINT
  if (fix == 1) {
    errs[errN % ERR_MAX] = distToRef(lat, lon);
    errN++;
  }
#endif

#if PRINT_STATUS
  Serial.printf("# node %s | %s | ", node, utc);
  if (fix == 1) Serial.printf("fix %.6f, %.6f", lat, lon);
  else if (fix == 2) Serial.printf("ESTIMATED %.6f, %.6f", lat, lon);
  else Serial.print("NO FIX");
  Serial.printf(" | RSSI %.1f dBm SNR %.1f dB | rx %lu missed %lu bad %lu\n",
                rssi, snr,
                (unsigned long)pktCount, (unsigned long)missing.size(), (unsigned long)pktBad);
#endif
#if HAVE_REF_POINT
  printRefStats();
#endif
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  Serial.println("# UMUAS base station");
  initRadio();
  Serial.println("node,fix,lat,lon,time,ref,rssi_dbm,snr_db");
}

void loop() {
  static uint32_t lastHeard = 0, lastWarn = 0;
  uint32_t now = millis();

  if (rxFlag) {
    rxFlag = false;
    uint8_t buf[256];
    size_t len = radio.getPacketLength();
    if (len > sizeof(buf)) len = sizeof(buf);
    int16_t st = radio.readData(buf, len);
    float rssi = radio.getRSSI();
    float snr = radio.getSNR();
    if (st == RADIOLIB_ERR_NONE) {
      handlePacket(buf, len, rssi, snr);
      lastHeard = now;
    } else if (st == RADIOLIB_ERR_CRC_MISMATCH) {
      pktBad++;
#if PRINT_STATUS
      Serial.printf("# CRC error (RSSI %.1f dBm)\n", rssi);
#endif
    } else {
      Serial.printf("# readData failed (%d)\n", st);
    }
    radio.startReceive();
  }

#if PRINT_STATUS
  if (now - lastHeard > 5000 && now - lastWarn > 5000) {
    lastWarn = now;
    Serial.printf("# nothing heard for %lu s\n", (unsigned long)((now - lastHeard) / 1000));
  }
#endif
}
