#include "Gnss.h"
#include "Halt.h"

GnssReceiver::GnssReceiver() //tells TinyGPSCustom to extract field 9, which is hAcc in the PUBX,00 sentence.
    : horizontalAccuracy(gps, "PUBX", 9) {
}


void GnssReceiver::begin() {
    Serial1.setRxBufferSize(1024);
    Serial1.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);

    // Give the module time to boot: its first output shows it is awake.
    uint32_t start = millis();
    while (!Serial1.available() && millis() - start < 2000) {
        delay(10);
    }

    configureModule();
}

void GnssReceiver::update() {
    while (Serial1.available()) {
        gps.encode(Serial1.read());
    }
	// save new horizontal accuracy
    if (horizontalAccuracy.isUpdated()) {
        horizontalAccuracyMeters = atof(horizontalAccuracy.value());
        horizontalAccuracyReceived = true;
        lastAccuracyUpdate = millis();
    }

    // request horizontal accuracy every 0.4 s
    if (millis() - lastAccuracyRequest >= 400) {
        Serial1.print("$PUBX,00*33\r\n");
        lastAccuracyRequest = millis();
    }
}


void GnssReceiver::formatTime(char *output, size_t outputSize) {
    TinyGPSDate &date = gps.date;
    TinyGPSTime &time = gps.time;

    // All zeros tells the receiver that we have no current time.
    if (!date.isValid() || !time.isValid() || time.age() > MAX_AGE_MS) {
        snprintf(output, outputSize, "0000-00-00T00:00:00.00Z");
        return;
    }

    snprintf(output, outputSize, "%04d-%02d-%02dT%02d:%02d:%02d.%02dZ",
             date.year(), date.month(), date.day(),
             time.hour(), time.minute(), time.second(), time.centisecond());
}

// u-blox UBX-CFG-VALSET: 5 Hz position updates, RMC sentences only.
void GnssReceiver::configureModule() {
    uint8_t message[] = {
        0x06, 0x8A,              // class and ID
        0x00, 0x00,              // payload length, filled in below
        0x00, 0x01, 0x00, 0x00,  // version 0, store in RAM

        0x01, 0x00, 0x21, 0x30, 0xC8, 0x00,  // measurement period: 200 ms
        0xAC, 0x00, 0x91, 0x20, 0x01,        // RMC on
        0xBB, 0x00, 0x91, 0x20, 0x00,        // other NMEA sentences off
        0xCA, 0x00, 0x91, 0x20, 0x00,
        0xC0, 0x00, 0x91, 0x20, 0x00,
        0xC5, 0x00, 0x91, 0x20, 0x00,
        0xB1, 0x00, 0x91, 0x20, 0x00,
    };
    message[2] = sizeof(message) - 4;  // excludes class, ID and length

    // UBX checksum over everything after the two sync bytes.
    uint8_t checksumA = 0;
    uint8_t checksumB = 0;
    for (uint8_t byte : message) {
        checksumA += byte;
        checksumB += checksumA;
    }

    Serial1.write(0xB5);
    Serial1.write(0x62);
    Serial1.write(message, sizeof(message));
    Serial1.write(checksumA);
    Serial1.write(checksumB);

    if (!waitForAcknowledgement()) {
        halt("GNSS did not accept its configuration");
    }

    Serial.println("[GNSS] Configuration accepted.");
}

// Scans the incoming stream for UBX-ACK-ACK. A NAK or one second of silence fails.
bool GnssReceiver::waitForAcknowledgement() {
    const uint8_t ack[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A};
    size_t matched = 0;
    uint32_t start = millis();

    while (millis() - start < 1000) {
        if (!Serial1.available()) {
            delay(1);
            continue;
        }

        uint8_t byte = Serial1.read();

        if (matched == 3 && byte == 0x00) {
            return false;  // same header with ID 0 is a NAK
        }

        if (byte == ack[matched]) {
            matched++;
        } else {
            matched = (byte == ack[0]) ? 1 : 0;
        }

        if (matched == sizeof(ack)) {
            return true;
        }
    }

    return false;
}

bool GnssReceiver::hasFix() {
    return gps.location.isValid() && gps.location.age() < MAX_AGE_MS;
}

double GnssReceiver::getLatitude() {
    return gps.location.lat();
}

double GnssReceiver::getLongitude() {
    return gps.location.lng();
}

double GnssReceiver::getSpeed() {
    return gps.speed.mps();
}

double GnssReceiver::getCourse() {
    return gps.course.deg();
}

bool GnssReceiver::isSpeedUpdated() {
    return gps.speed.isUpdated();
}


// The documentation supports treating the MAX-M10S hAcc as a 1-sigma horizontal accuracy estimate, rather than a 95% accuracy radius. We can therefore convert it into the measurement variance needed by our Kalman filter.
float GnssReceiver::getHorizontalAccuracy() const {
    return horizontalAccuracyMeters;
}

bool GnssReceiver::hasHorizontalAccuracy() const {
    return horizontalAccuracyReceived &&
           millis() - lastAccuracyUpdate < MAX_AGE_MS;
}

bool GnssReceiver::isLocationUpdated() {
    return gps.location.isUpdated();
}