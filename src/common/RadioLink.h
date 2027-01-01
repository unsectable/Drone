#pragma once

#include "TrackerConfig.h"
#include <Arduino.h>
#include <RadioLib.h>

struct ReceivedRadioPacket {
    char data[TrackerConfig::PACKET_BUFFER_SIZE]; // only valid if status is
                                                  // RADIOLIB_ERR_NONE
    float rssi;
    float snr;
    int16_t status;
};

// The radio is always listening, except while send() is transmitting.
class RadioLink {
  public:
    RadioLink();

    void begin();
    void update();
    bool packetAvailable() const;
    ReceivedRadioPacket receive();
    int16_t send(const char *data);

  private:
    enum class RadioState { LISTENING, TRANSMITTING };

    SX1262 radio;

    static volatile bool packetReady;
    static volatile bool transmitComplete;
    static volatile RadioState state;

	uint32_t transmitStartMs = 0;

    void startListening();
    static void onDio1();
};
