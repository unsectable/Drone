#include <Arduino.h>
#include <queue>

#include "RadioLink.h"
#include "TrackerConfig.h"
#include "TrackerPacket.h"

RadioLink radio;

std::queue<uint16_t> missingPackets;

bool sequenceInitialized = false;
uint16_t expectedReference = 0;

uint8_t resendAttempts = 0;

// Print a received packet with its radio information.
void printPacket(const TrackerPacket &packet, float rssi, float snr) {
    Serial.print(packet.node);
    Serial.print(',');
    Serial.print(packet.fix);
    Serial.print(',');
    Serial.print(packet.latitude, 6);
    Serial.print(',');
    Serial.print(packet.longitude, 6);
    Serial.print(',');
    Serial.print(packet.utcTime);
    Serial.print(',');
    Serial.print(packet.reference);
    Serial.print(',');
    Serial.print(rssi);
    Serial.print(',');
    Serial.println(snr);
}

// Process a valid packet.
// Returns true if it belongs to the forward sequence.
bool processPacket(const TrackerPacket &packet) {
    const uint16_t referenceCount = TrackerConfig::REFERENCE_COUNT;

    if (!sequenceInitialized) {
        expectedReference = (packet.reference + 1) % referenceCount;
        sequenceInitialized = true;

        return false;
    }

    uint16_t distance =
        (packet.reference + referenceCount - expectedReference) %
        referenceCount;

    bool requested =
        !missingPackets.empty() && packet.reference == missingPackets.front();

    // detect reboot
    if (packet.reference < 5 && distance >= 10 && !requested) {
        Serial.println("# Tracker restart detected.");

        missingPackets = {};
        resendAttempts = 0;
        expectedReference = (packet.reference + 1) % referenceCount;

        return false;
    }

    if (distance < referenceCount / 2) {
        // This is a new packet.
        // Every reference before it that we expected is missing.
        for (uint16_t i = 0; i < distance; i++) {
            if (missingPackets.size() < referenceCount) {
                missingPackets.push(expectedReference);
            }

            expectedReference = (expectedReference + 1) % referenceCount;
        }

        expectedReference = (packet.reference + 1) % referenceCount;

        return true;
    }

    // This is an old packet, possibly a retransmission.
    // Only remove it if it is the oldest missing reference.
    if (!missingPackets.empty() && packet.reference == missingPackets.front()) {

        Serial.print("# Recovered reference: ");
        Serial.println(packet.reference);

        missingPackets.pop();
        resendAttempts = 0;
    }

    return false;
}

// Request the oldest missing packet.
void requestOldestMissing() {
    // Remove references that have already received the maximum
    // number of successfully transmitted requests.
    while (!missingPackets.empty() &&
           resendAttempts >= TrackerConfig::MAX_RESEND_ATTEMPTS) {

        Serial.print("# Giving up on reference: ");
        Serial.println(missingPackets.front());

        missingPackets.pop();
        resendAttempts = 0;
    }

    if (missingPackets.empty()) {
        return;
    }

    char request[16];

    snprintf(request, sizeof(request), "R,%u", missingPackets.front());

    int16_t status = radio.send(request);

    if (status == RADIOLIB_ERR_NONE) {
        resendAttempts++;

        Serial.print("# Requested reference: ");
        Serial.println(missingPackets.front());
    } else {
        // Keep the reference and retry count unchanged.
        Serial.print("# Request transmission failed: ");
        Serial.println(status);
    }
}

// Receive and process all available packets.
// Send at most one resend request after processing them.
void receivePackets() {
    bool newPacketReceived = false;

    while (radio.packetAvailable()) {
        ReceivedRadioPacket received = radio.receive();

        if (received.status != RADIOLIB_ERR_NONE) {
            Serial.print("# Receive error: ");
            Serial.println(received.status);
            continue;
        }

        TrackerPacket packet;

        if (!TrackerPacket::parse(received.data, packet)) {
            Serial.println("# Invalid packet received.");
            continue;
        }

        printPacket(packet, received.rssi, received.snr);

        if (processPacket(packet)) {
            newPacketReceived = true;
        }
    }

    if (newPacketReceived) {
        requestOldestMissing();
    }
}

void setup() {
    Serial.begin(115200);

    radio.begin();

    Serial.println("# Base station ready.");
}

void loop() {
    radio.update();
    receivePackets();
}