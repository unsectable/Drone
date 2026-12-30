#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "TrackerConfig.h"

struct ReceivedRadioPacket {
    char data[TrackerConfig::PACKET_BUFFER_SIZE];  // only valid if status is RADIOLIB_ERR_NONE
    float rssi;
    float snr;
    int16_t status;
};

// The radio is always listening, except while send() is transmitting.
class RadioLink {
public:
    RadioLink();

    void begin();
    bool packetAvailable() const;
    ReceivedRadioPacket receive();
    int16_t send(const char *data);

private:
    SX1262 radio;
    static volatile bool packetReady;

    void startListening();
    static void onDio1();
};
