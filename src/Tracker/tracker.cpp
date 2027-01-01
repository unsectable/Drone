
#include <Arduino.h>
#include <Wire.h>

// Increase the Arduino loop task stack for INSLIB.
SET_LOOP_TASK_STACK_SIZE(20 * 1024);

#define LOG_MODE                                                               \
    0 // Set to 1 to also stream motion sensor and GNSS data over USB as CSV.
#define DEBUG_MODE                                                             \
    0 // Set to 1 to simulate gps outages, and stop radio trasmissions on a
      // cycle

#include "Gnss.h"
#include "Halt.h"
#include "MotionSensors.h"
#include "PositionTracking.h"
#include "RadioLink.h"
#include "TrackerPacket.h"

#if DEBUG_MODE
#include "DebugConfig.h"
#endif

#if DEBUG_MODE
uint32_t lastDebugLog = 0;
#endif

PositionTracking positionTracking;
MotionSensors sensors;
RadioLink radio;
GnssReceiver gnss;

const char NODE_ID[] = "T1";
const uint32_t TRANSMIT_INTERVAL_MS = 1000;
const uint32_t BATTERY_INTERVAL_MS = 10000;
const int BATTERY_PIN = D0;

// Sent packets, indexed by reference, for resend requests. "" means none yet.
char history[TrackerConfig::REFERENCE_COUNT][TrackerConfig::PACKET_BUFFER_SIZE];

uint16_t nextReference = 0;
uint32_t lastTransmit = 0;
uint32_t lastBatteryCheck = 0;

#if LOG_MODE
const uint32_t SENSOR_INTERVAL_MS = 100;
uint32_t lastSensorRead = 0;

void printSensorLog() {
    MotionReading reading = sensors.read();

    // GNSS columns contain the latest values whenever a fix is available.
    char gnssFields[100] = "0,,,,,";

    if (gnss.hasFix()) {
        char utcTime[TrackerConfig::UTC_TIME_SIZE];
        gnss.formatTime(utcTime, sizeof(utcTime));

        snprintf(gnssFields, sizeof(gnssFields), "1,%.6f,%.6f,%.2f,%.2f,%s",
                 gnss.getLatitude(), gnss.getLongitude(), gnss.getSpeed(),
                 gnss.getCourse(), utcTime);
    }

    char row[240];
    int length =
        snprintf(row, sizeof(row),
                 "%lu,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%s\n",
                 (unsigned long)reading.timeUs, reading.ax, reading.ay,
                 reading.az, reading.gx, reading.gy, reading.gz, reading.mx,
                 reading.my, reading.mz, gnssFields);

    // Drop the row rather than stall the radio when USB cannot keep up.
    if (length > 0 && length < sizeof(row) &&
        Serial.availableForWrite() >= length) {
        Serial.write((const uint8_t *)row, length);
    }
}
#endif

void printBatteryVoltage() {
    // Average several samples to reduce ADC noise.
    uint32_t totalMillivolts = 0;
    for (int i = 0; i < 16; i++) {
        totalMillivolts += analogReadMilliVolts(BATTERY_PIN);
        delayMicroseconds(200);
    }

    // The board halves the battery voltage before it reaches the pin.
    float volts = totalMillivolts / 16.0f * 2.0f / 1000.0f;

    const char *note = "";
    if (volts < 2.0f) {
        note = ", no battery detected";
    } else if (volts < 3.5f) {
        note = ", LOW";
    }

    Serial.printf("[BATTERY] %.2f V%s\n", volts, note);
}

void sendPosition() {
    TrackerPacket packet;
    strcpy(packet.node, NODE_ID);

    packet.fix = gnss.hasFix();
#if DEBUG_MODE
    if (DebugConfig::isOutage(millis())) {
        packet.fix = false; // use the estimate, as in a real outage
    }
#endif

    if (packet.fix) {
        packet.latitude = gnss.getLatitude();
        packet.longitude = gnss.getLongitude();
    } else if (positionTracking.getPosition(packet.latitude,
                                            packet.longitude)) {
        Serial.println("[POSITION] Using estimated position");
    } else {
        packet.latitude = 0.0;
        packet.longitude = 0.0;
    }

    gnss.formatTime(packet.utcTime, sizeof(packet.utcTime));

    packet.reference = nextReference;
    nextReference = (nextReference + 1) % TrackerConfig::REFERENCE_COUNT;

    // Save before sending, so it can be resent even if this transmission fails.
    char *message = history[packet.reference];
    packet.format(message, TrackerConfig::PACKET_BUFFER_SIZE);

#if DEBUG_MODE
    if (DebugConfig::isOutage(millis())) {
        return;
    }
#endif

    int16_t status = radio.send(message);

    if (status == RADIOLIB_ERR_NONE) {
        Serial.printf("[TX] %s\n", message);
    } else {
        Serial.printf("[TX] Failed: %d\n", status);
    }
}

// The base station asks for a lost packet with "R,<reference>".
void handleResendRequest() {
    if (!radio.packetAvailable()) {
        return;
    }
#if DEBUG_MODE
    if (DebugConfig::isOutage(millis())) {
        radio.receive(); // Discard the packet and resume listening.
        return;
    }
#endif

    ReceivedRadioPacket received = radio.receive();
    if (received.status != RADIOLIB_ERR_NONE) {
        Serial.printf("[ARQ] Request read failed: %d\n", received.status);
        return;
    }

    unsigned int reference;
    char extra; // only filled if there is unwanted text after the number

    if (sscanf(received.data, "R,%u%c", &reference, &extra) != 1 ||
        reference >= TrackerConfig::REFERENCE_COUNT) {
        return;
    }

    if (history[reference][0] == '\0') {
        Serial.printf("[ARQ] No saved packet %u\n", reference);
        return;
    }

    Serial.printf("[ARQ] Resending %u\n", reference);

    int16_t status = radio.send(history[reference]);
    if (status != RADIOLIB_ERR_NONE) {
        Serial.printf("[ARQ] Resend failed: %d\n", status);
    }
}

void setup() {
    Serial.begin(115200);

    // Wait briefly for a USB host so boot messages are visible; fine without
    // one.
    uint32_t start = millis();
    while (!Serial && millis() - start < 3000) {
        delay(10);
    }

    Serial.println("\n[TRACKER] Starting");
    printBatteryVoltage();

    // Mark every history slot empty.
    for (int i = 0; i < TrackerConfig::REFERENCE_COUNT; i++) {
        history[i][0] = '\0';
    }

    Wire.begin(SDA, SCL);
    Wire.setClock(400000);
    sensors.begin();

    gnss.begin();
    radio.begin();

    if (!positionTracking.begin()) {
        halt("position tracking initialization failed");
    }

    lastTransmit = millis();
    lastBatteryCheck = millis();

    Serial.println("[TRACKER] Running");
#if LOG_MODE
    Serial.println("t_us,ax,ay,az,gx,gy,gz,mx,my,mz,gnss_available,"
                   "lat,lon,speed_mps,course_deg,utc");
    lastSensorRead = millis();
#endif

#if DEBUG_MODE
    lastDebugLog = millis();
    Serial.println("[DEBUG] GPS outage test started");
#endif
}

void loop() {
    radio.update();
    gnss.update();
    handleResendRequest();

#if DEBUG_MODE
    const bool gpsAvailable = gnss.hasFix() && !DebugConfig::isOutage(millis());
#else
    const bool gpsAvailable = gnss.hasFix();
#endif

    if (gpsAvailable) {
        if (gnss.isLocationUpdated() && gnss.hasHorizontalAccuracy()) {
            positionTracking.setGnssPosition(gnss.getLatitude(),
                                             gnss.getLongitude(),
                                             gnss.getHorizontalAccuracy());
        }

        if (gnss.isSpeedUpdated()) {
            positionTracking.setGroundSpeed(gnss.getSpeed());
        }
    }

    if (sensors.isImuUpdated()) {
        bool newMagSample = sensors.isMagnetometerUpdated();
        MotionReading reading = sensors.read();

        positionTracking.update(reading, newMagSample);
    }

    uint32_t now = millis();

    if (now - lastTransmit >= TRANSMIT_INTERVAL_MS) {
        lastTransmit = now;
        sendPosition();
    }

#if !DEBUG_MODE
    if (now - lastBatteryCheck >= BATTERY_INTERVAL_MS) {
        lastBatteryCheck = now;
        printBatteryVoltage();
    }
#endif

#if LOG_MODE
    if (now - lastSensorRead >= SENSOR_INTERVAL_MS) {
        lastSensorRead = now;
        printSensorLog();

        // gps accuracy
        if (gnss.hasHorizontalAccuracy()) {
            Serial.print("GPS accuracy: ");
            Serial.print(gnss.getHorizontalAccuracy());
            Serial.println(" m");
        }
    }

#endif

#if DEBUG_MODE
    if (now - lastDebugLog >= DebugConfig::LOG_INTERVAL_MS) {
        lastDebugLog = now;

        double latitude;
        double longitude;

        Serial.print("\n\n[DEBUG] ");
        Serial.print(DebugConfig::isOutage(now)
                         ? "\033[31mGPS OUTAGE\033[0m"      // red
                         : "\033[32mGPS AVAILABLE\033[0m"); // green
        Serial.print(" | INS ");
        Serial.print(positionTracking.isReady() ? "READY" : "NOT READY");

        if (positionTracking.getPosition(latitude, longitude)) {
            Serial.printf(" | Pos: %.6f, %.6f\n", latitude, longitude);
            if (gnss.hasFix()) {
                double north = (latitude - gnss.getLatitude()) * 111320.0;
                double east = (longitude - gnss.getLongitude()) * 111320.0 *
                              cos(latitude * PI / 180.0);
                Serial.printf("[DEBUG] Estimate is %.1f m from GPS\n",
                              sqrt(north * north + east * east));
            }
        } else {
            Serial.println(" | Position unavailable");
        }
    }
#endif
}
