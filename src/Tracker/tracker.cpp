/*
 * Tracker firmware - XIAO ESP32S3 + Wio-SX1262 + GNSS + LSM6DS3TR-C + LIS3MDL
 *
 * LoRa packet format (sent once per second):
 *   node,fix,lat,lon,time,reference number
 *
 *   fix   1 = position valid, 0 = no fix (lat/lon are 0)
 *   time  GNSS UTC time as YYYY-MM-DDTHH:MM:SS.CCZ (CC = centiseconds 10^-2 s), or
 *         0000-00-00T00:00:00.00Z if GNSS time is not valid
    
 *
 * IMU / magnetometer are initialised at boot and sampled at SENSOR_PERIOD_MS,
 * but the values are only stored in globals (for the Kalman filter later).
 *
 * Set LOG_MODE to 1 to also print raw sensor data over USB at 100 Hz, for matlab/replay_log.m.
 * Other messages start with '[', so the replay script skips them.
 */

#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_LSM6DS3TRC.h>
#include <Adafruit_LIS3MDL.h>
#include <RadioLib.h>

#define NODE_ID            "T1"
#define SERIAL_BAUD        115200

#define GNSS_RX_PIN        D7      // ESP RX <- GNSS TX
#define GNSS_TX_PIN        D6      // ESP TX -> GNSS RX
#define GNSS_BAUD          9600

#define VBAT_PIN           D0
#define VBAT_DIVIDER       2.0f

#define LORA_FREQ_MHZ      915.0
#define LORA_BW_KHZ        125.0
#define LORA_SF            9
#define LORA_CR            5       // 4/5
#define LORA_SYNC_WORD     0x12    // private network
#define LORA_POWER_DBM     14
#define LORA_PREAMBLE      8
#define LORA_TCXO_V        1.8     

#define LORA_CS            41
#define LORA_DIO1          39
#define LORA_RST           42
#define LORA_BUSY          40
#define LORA_RXEN          38      // RF switch RX-enable

#define LOG_MODE           0       // 1 = print raw GNSS + IMU + mag over USB

// Timing
#if LOG_MODE
#define SENSOR_PERIOD_MS   10      // 100 Hz
#else
#define SENSOR_PERIOD_MS   100     // IMU/mag sample rate (10 Hz)
#endif
#define TX_PERIOD_MS       1000    // LoRa transmit interval
#define GNSS_RATE_HZ       5       // MAX-M10S navigation/output rate (1-10)
#define GNSS_MAX_AGE_MS    500     // fix considered stale after this (~2.5x the 200 ms GNSS period)
#define BAT_PERIOD_MS      10000   // battery check interval
#define BAT_LOW_V          3.5f    // warn below this (check against the battery's datasheet)
#define BAT_MIN_VALID_V    2.0f    // below this, assume no battery is connected (USB power)


#define ARQ_SIZE 1000 // Number of packets saved in ARQ
#define PACKET_SIZE 96 // Max packet size. Can be optimized, empty space



TinyGPSPlus gps;
HardwareSerial &gnssSerial = Serial1;
Adafruit_LSM6DS3TRC imu;
Adafruit_LIS3MDL mag;
SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);

bool imuOk = false, magOk = false, radioOk = false;

volatile bool txDoneFlag = false;  // set by the DIO1 interrupt when a transmission finishes
volatile bool rxDoneFlag = false;  // received radio request from base
volatile bool txBusy = false;               // true while a packet is on the air
uint32_t txStartMs = 0;

char txBuf[PACKET_SIZE];                    // must stay valid until the transmission completes
char arqHist[ARQ_SIZE][PACKET_SIZE]; // Stores previous packets for ARQ system
uint16_t refNumber = 0; // Current reference number for ARQ. Resets at ARQ_SIZE


void IRAM_ATTR onRadio() {
  if (txBusy) txDoneFlag = true; // Done sending
  else rxDoneFlag = true; // Done receiving
}

// Latest raw sensor values (nothing is done with these yet work with these)
float ax = 0, ay = 0, az = 0;      // m/s^2
float gx = 0, gy = 0, gz = 0;      // rad/s
float mx = 0, my = 0, mz = 0;      // uT
uint32_t lastMotionUs = 0;         // micros() when the sensors were read


float readBattery() {
  uint32_t sum = 0;
  const int N = 16;
  for (int i = 0; i < N; i++) {
    sum += analogReadMilliVolts(VBAT_PIN);
    delayMicroseconds(200);
  }
  return (sum / (float)N) * VBAT_DIVIDER / 1000.0f;
}

// Warning only. There is no low-voltage cutoff yet.
void checkBattery() {
  float v = readBattery();
  if (v < BAT_MIN_VALID_V) {
    Serial.printf("[BAT] %.2f V, no battery detected\n", v);
  } else {
    Serial.printf("[BAT] %.2f V%s\n", v, v < BAT_LOW_V ? "  *** LOW BATTERY ***" : "");
  }
}

void feedGnss() {
  while (gnssSerial.available()) {
    gps.encode((char)gnssSerial.read());
  }
}

// Sends a UBX-CFG-VALSET message (RAM layer only, so it is re-applied every boot).
static void ubxSendValset(const uint8_t *items, size_t n) {
  uint16_t len = 4 + n;                                   
  const uint8_t head[] = {0x06, 0x8A, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8),
                          0x00,                           
                          0x01,                           
                          0x00, 0x00};                    
  uint8_t ckA = 0, ckB = 0;
  gnssSerial.write((uint8_t)0xB5);
  gnssSerial.write((uint8_t)0x62);
  for (uint8_t b : head) { 
    gnssSerial.write(b); ckA += b; ckB += ckA; 
  }
  for (size_t i = 0; i < n; i++) { 
    gnssSerial.write(items[i]); ckA += items[i]; ckB += ckA; 
  }
  gnssSerial.write(ckA);
  gnssSerial.write(ckB);
  gnssSerial.flush();
}

// Sets the measurement rate and limits NMEA output to RMC only, so 5 Hz fits in 9600 baud.
// The function written below was done with the help of AI (sad) since I had trouble figuring out how to remove certain data from the gnss as it was causing memory overflow for the selected baud.
void configureGnss() {
  uint16_t periodMs = 1000 / GNSS_RATE_HZ;
  const uint8_t items[] = {
    // CFG-RATE-MEAS (0x30210001), U2, measurement period in ms
    0x01, 0x00, 0x21, 0x30, (uint8_t)(periodMs & 0xFF), (uint8_t)(periodMs >> 8),
    // CFG-MSGOUT-NMEA_ID_RMC_UART1 (0x209100AC) = 1  (keep: position + date + time)
    0xAC, 0x00, 0x91, 0x20, 0x01,
    // CFG-MSGOUT-NMEA_ID_GGA_UART1 (0x209100BB) = 0
    0xBB, 0x00, 0x91, 0x20, 0x00,
    // CFG-MSGOUT-NMEA_ID_GLL_UART1 (0x209100CA) = 0
    0xCA, 0x00, 0x91, 0x20, 0x00,
    // CFG-MSGOUT-NMEA_ID_GSA_UART1 (0x209100C0) = 0
    0xC0, 0x00, 0x91, 0x20, 0x00,
    // CFG-MSGOUT-NMEA_ID_GSV_UART1 (0x209100C5) = 0
    0xC5, 0x00, 0x91, 0x20, 0x00,
    // CFG-MSGOUT-NMEA_ID_VTG_UART1 (0x209100B1) = 0
    0xB1, 0x00, 0x91, 0x20, 0x00,
  };
  ubxSendValset(items, sizeof(items));
  Serial.printf("[GNSS] Sent config: %d Hz, RMC only.\n", GNSS_RATE_HZ);
}

// Waits for the GNSS to answer a CFG-VALSET: 1 = accepted, 0 = rejected, -1 = no answer.
int waitForAck(uint32_t timeoutMs) {
  // UBX-ACK-ACK / UBX-ACK-NAK for message 0x06 0x8A. Byte 3 is 1 for ACK, 0 for NAK.
  const uint8_t want[8] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A};
  uint8_t win[8] = {0};
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (gnssSerial.available()) {
      uint8_t b = gnssSerial.read();
      gps.encode((char)b);
      memmove(win, win + 1, 7);
      win[7] = b;
      bool match = win[3] <= 1;
      for (int i = 0; i < 8; i++) {
        if (i != 3 && win[i] != want[i]) match = false;
      }
      if (match) return win[3];
    }
    delay(1);
  }
  return -1;
}

void initGnss() {
  gnssSerial.setRxBufferSize(1024);
  gnssSerial.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);
  Serial.printf("[GNSS] UART started at %d baud.\n", GNSS_BAUD);

  // Wait until the module is talking, so the config isn't sent while it is still booting
  uint32_t t0 = millis();
  while (!gnssSerial.available() && millis() - t0 < 2000) { delay(10); }
  if (!gnssSerial.available()) Serial.println("[GNSS] No data yet. Check wiring if this continues.");

  for (int attempt = 1; attempt <= 3; attempt++) {
    configureGnss();
    int ack = waitForAck(1000);
    if (ack == 1) {
      Serial.println("[GNSS] Config accepted.");
      return;
    }
    Serial.printf("[GNSS] Config %s (attempt %d of 3).\n", ack == 0 ? "REJECTED" : "not acknowledged", attempt);
  }
  Serial.println("[GNSS] CONFIG NOT CONFIRMED. Update rate may be wrong.");
}

bool hasFix() {
  return gps.location.isValid() && gps.location.age() < GNSS_MAX_AGE_MS;
}

void formatGnssTime(char *out, size_t len) {
  if (!gps.date.isValid() || !gps.time.isValid() || gps.time.age() > GNSS_MAX_AGE_MS) {
    snprintf(out, len, "0000-00-00T00:00:00.00Z");
    return;
  }
  snprintf(out, len, "%04d-%02d-%02dT%02d:%02d:%02d.%02dZ",
           gps.date.year(), gps.date.month(), gps.date.day(),
           gps.time.hour(), gps.time.minute(), gps.time.second(),
           gps.time.centisecond());
}


void initImu() {
  const uint8_t addrs[] = {0x6A, 0x6B};
  for (uint8_t a : addrs) {
    if (imu.begin_I2C(a, &Wire)) {
      imu.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
      imu.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
      imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
      imu.setGyroDataRate(LSM6DS_RATE_104_HZ);
      imuOk = true;
      Serial.printf("[IMU] LSM6DS3TR-C found at 0x%02X\n", a);
      return;
    }
  }
  Serial.println("[IMU] NOT FOUND. Continuing without it.");
}

void initMag() {
  const uint8_t addrs[] = {0x1C, 0x1E};
  for (uint8_t a : addrs) {
    if (mag.begin_I2C(a, &Wire)) {
      mag.setPerformanceMode(LIS3MDL_MEDIUMMODE);
      mag.setOperationMode(LIS3MDL_CONTINUOUSMODE);
      mag.setDataRate(LIS3MDL_DATARATE_80_HZ);
      mag.setRange(LIS3MDL_RANGE_4_GAUSS);
      magOk = true;
      Serial.printf("[MAG] LIS3MDL found at 0x%02X\n", a);
      return;
    }
  }
  Serial.println("[MAG] NOT FOUND. Continuing without it.");
}


void readMotion() {
  lastMotionUs = micros();
  if (imuOk) {
    sensors_event_t a, g, t;
    imu.getEvent(&a, &g, &t);
    ax = a.acceleration.x; ay = a.acceleration.y; az = a.acceleration.z;
    gx = g.gyro.x;         gy = g.gyro.y;         gz = g.gyro.z;
  }
  if (magOk) {
    sensors_event_t m;
    mag.getEvent(&m);
    mx = m.magnetic.x; my = m.magnetic.y; mz = m.magnetic.z;
  }
}

#if LOG_MODE
// One row per IMU read. The GNSS columns are only filled in when a new RMC fix has arrived.
// Rows are dropped whole if USB can't keep up, never cut short.
void logRow() {
  static uint32_t dropped = 0;
  char gnss[80] = "0,,,,,";
  if (gps.speed.isUpdated() && gps.location.isValid()) {   // speed only comes from RMC
    char timeStr[28];
    formatGnssTime(timeStr, sizeof(timeStr));
    snprintf(gnss, sizeof(gnss), "1,%.6f,%.6f,%.2f,%.2f,%s",
             gps.location.lat(), gps.location.lng(), gps.speed.mps(), gps.course.deg(), timeStr);
  }
  char row[240];
  int n = snprintf(row, sizeof(row), "%lu,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%s\n",
                   (unsigned long)lastMotionUs, ax, ay, az, gx, gy, gz, mx, my, mz, gnss);
  if (n <= 0 || n >= (int)sizeof(row)) return;
  if (Serial.availableForWrite() < n) {
    dropped++;
    return;
  }
  Serial.write((const uint8_t *)row, n);
  if (dropped && Serial.availableForWrite() > 60) {
    Serial.printf("[LOG] %lu rows dropped\n", (unsigned long)dropped);
    dropped = 0;
  }
}
#endif


void initRadio() {
  Serial.println("[LORA] Initializing");
  radio.setRfSwitchPins(LORA_RXEN, RADIOLIB_NC);

  int16_t st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR,
                           LORA_SYNC_WORD, LORA_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[LORA] begin() with TCXO failed (%d), retrying with crystal.\n", st);
    st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR,
                     LORA_SYNC_WORD, LORA_POWER_DBM, LORA_PREAMBLE, 0.0);
  }
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[LORA] INIT FAILED, code %d. Continuing without radio.\n", st);
    return;
  }
  radio.setDio2AsRfSwitch(true);
  radio.setCurrentLimit(140.0);
  radio.setCRC(2);
  radio.setDio1Action(onRadio);   // fires when TX completes
  radioOk = true;
  Serial.println("[LORA] Ready.");
}

// Call every loop: finishes a transmission once the interrupt says it's done
void serviceRadio() {
  if (!txBusy) return;

  if (txDoneFlag) {
    txDoneFlag = false;
    bool sent = radio.getIrqFlags() & RADIOLIB_SX126X_IRQ_TX_DONE;   // read before finishTransmit() clears it
    int16_t st = radio.finishTransmit();
    txBusy = false;
    rxDoneFlag = false;
    radio.startReceive();

    if (!sent) {
      Serial.println("[TX] FAILED, radio did not report TX done");
    } else if (st == RADIOLIB_ERR_NONE) {
      Serial.printf("[TX] %s (%lu ms)\n", txBuf, (unsigned long)(millis() - txStartMs));
    } else {
      Serial.printf("[TX] FAILED, code %d\n", st);
    }
  } else if (millis() - txStartMs > 2000) {   // airtime is about 0.3 s if it takes longer there is a problem
    radio.finishTransmit();
    txBusy = false;
    Serial.println("[TX] Timeout, radio reset to standby.");
  }
}

void arqSave(const char *pkt) {
  strcpy(arqHist[refNumber], pkt);
  refNumber = (refNumber + 1) % ARQ_SIZE;
}

void sendPacket() {
  char pkt[PACKET_SIZE];

  bool fix = hasFix();
  double lat = fix ? gps.location.lat() : 0.0;
  double lon = fix ? gps.location.lng() : 0.0;
  char timeStr[28];
  formatGnssTime(timeStr, sizeof(timeStr));
  
  int n = snprintf(pkt, sizeof(pkt), "%s,%d,%.6f,%.6f,%s,%u",
  NODE_ID, fix ? 1 : 0, lat, lon, timeStr, refNumber);

  if (n <= 0 || n >= (int)sizeof(pkt)) {
    Serial.println("[LORA] Packet formatting error, skipped.");
    return;
  }

  arqSave(pkt);

  if (txBusy) {
    Serial.println("[TX] Previous packet still on air, skipped.");
    return;
  }

  strcpy(txBuf, pkt); // Copy pkt into txBuf if all conditions met. 
  // I think txBuf is redundant, but whatever problem for later me


  txDoneFlag = false;
  int16_t st = radio.startTransmit((uint8_t *)txBuf, n);
  if (st == RADIOLIB_ERR_NONE) {
    txBusy = true;
    txStartMs = millis();
  } else {
    Serial.printf("[TX] start FAILED, code %d\n", st);
  }
}

// Resends a saved packet when the base asks with "R,(number)"
void arqListen(){
  if (txBusy || !rxDoneFlag) return; // nothing received
  rxDoneFlag = false;

  char req[16] = {0}; // zeros mark the end of the text. 16 is arbitrary, max message would be 5 long "R,999"
  unsigned int requestNumber;
  radio.readData((uint8_t *)req, sizeof(req) - 1); // keep the last zero, end of string

  // ignore bad requests, out of range numbers, and empty slots
  if (sscanf(req, "R,%u", &requestNumber) != 1
     || requestNumber >= ARQ_SIZE
     || !arqHist[requestNumber][0]) // all packets start with "T"
      return;
  strcpy(txBuf, arqHist[requestNumber]); // fetch the saved packet
  if (radio.startTransmit((uint8_t *)txBuf, strlen(txBuf)) == RADIOLIB_ERR_NONE) {
    txBusy = true;  // serviceRadio() finishes it
    txStartMs = millis();
  }
}

void setup() {
#if LOG_MODE && ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxBufferSize(4096);    // room for about 0.3 s of log rows
#endif
  Serial.begin(SERIAL_BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) { delay(10); } 
  Serial.println("\nTracker boot");

  analogReadResolution(12);
  checkBattery();

  Wire.begin(SDA, SCL);          // XIAO defaults: D4 / D5
  Wire.setClock(400000);
  initImu();
  initMag();

  initGnss();
  initRadio();

  Serial.println("Running");
#if LOG_MODE
  Serial.println("t_us,ax,ay,az,gx,gy,gz,mx,my,mz,gnss_new,lat,lon,speed_mps,course_deg,utc");
#endif
}

void loop() {
  static uint32_t lastSensor = 0, lastTx = 0, lastBat = 0;

  feedGnss();                      
  serviceRadio(); 
  arqListen();                
  uint32_t now = millis();

  if (now - lastSensor >= SENSOR_PERIOD_MS) {
    lastSensor += SENSOR_PERIOD_MS;                             // keeps the average rate exact
    if (now - lastSensor >= SENSOR_PERIOD_MS) lastSensor = now; // fell behind, don't try to catch up
    readMotion();
#if LOG_MODE
    logRow();
#endif
  }

  if (now - lastTx >= TX_PERIOD_MS) {
    lastTx = now;
    if (radioOk) sendPacket();
  }

  if (now - lastBat >= BAT_PERIOD_MS) {
    lastBat = now;
    checkBattery();
  }
}