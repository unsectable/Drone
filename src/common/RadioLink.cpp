#include "RadioLink.h"
#include "Halt.h"

volatile bool RadioLink::packetReady = false;
volatile bool RadioLink::transmitComplete = false;
volatile RadioLink::RadioState RadioLink::state =
    RadioLink::RadioState::LISTENING;

// Every setup call must succeed, or the radio is not configured as we expect.
static void require(int16_t status, const char *step) {
    if (status != RADIOLIB_ERR_NONE) {
        halt(step, status);
    }
}

RadioLink::RadioLink()
    : radio(new Module(
          TrackerConfig::RADIO_CS_PIN, TrackerConfig::RADIO_DIO1_PIN,
          TrackerConfig::RADIO_RESET_PIN, TrackerConfig::RADIO_BUSY_PIN)) {}

void RadioLink::onDio1() {
    if (state == RadioState::TRANSMITTING) {
        transmitComplete = true;
    } else {
        packetReady = true;
    }
}

void RadioLink::begin() {
    // The board switches its antenna using both an RX enable pin and DIO2.
    radio.setRfSwitchPins(TrackerConfig::RADIO_RX_ENABLE_PIN, RADIOLIB_NC);

    require(radio.begin(TrackerConfig::RADIO_FREQUENCY_MHZ,
                        TrackerConfig::RADIO_BANDWIDTH_KHZ,
                        TrackerConfig::RADIO_SPREADING_FACTOR,
                        TrackerConfig::RADIO_CODING_RATE,
                        TrackerConfig::RADIO_SYNC_WORD,
                        TrackerConfig::RADIO_POWER_DBM,
                        TrackerConfig::RADIO_PREAMBLE_LENGTH,
                        TrackerConfig::RADIO_TCXO_VOLTAGE),
            "radio begin");

    require(radio.setDio2AsRfSwitch(true), "radio RF switch");
    require(radio.setCurrentLimit(TrackerConfig::RADIO_CURRENT_LIMIT_MA),
            "radio current limit");
    require(radio.setCRC(2), "radio CRC");
    radio.setDio1Action(onDio1);

    startListening();
    Serial.println("# [RADIO] Ready.");
}

void RadioLink::update() {
    if (state != RadioState::TRANSMITTING) {
        return;
    }

    if (transmitComplete) {
        require(radio.finishTransmit(), "radio finish transmit");
        startListening();
    } else if (millis() - transmitStartMs >=
               TrackerConfig::TRANSMIT_TIMEOUT_MS) {
        Serial.println("# [RADIO] Transmit timeout.");
        radio.finishTransmit();
        startListening();
    }
}

void RadioLink::startListening() {
    state = RadioState::LISTENING;
    packetReady = false;
    transmitComplete = false;

    require(radio.startReceive(), "radio receive");
}

bool RadioLink::packetAvailable() const { return packetReady; }

ReceivedRadioPacket RadioLink::receive() {
    ReceivedRadioPacket packet;
    size_t length = radio.getPacketLength();
    packet.rssi = radio.getRSSI();
    packet.snr = radio.getSNR();

    // The sender chooses the length: leave room for the terminator or reject
    // it.
    if (length >= sizeof(packet.data)) {
        packet.status = RADIOLIB_ERR_PACKET_TOO_LONG;
    } else {
        packet.status = radio.readData((uint8_t *)packet.data, length);
        packet.data[length] = '\0';
    }

    startListening();
    return packet;
}

int16_t RadioLink::send(const char *data) {
    if (state != RadioState::LISTENING || packetReady) {
        return -1;
    }

    state = RadioState::TRANSMITTING;
    transmitComplete = false;

    transmitStartMs = millis();
    int16_t status = radio.startTransmit((const uint8_t *)data, strlen(data));

    if (status != RADIOLIB_ERR_NONE) {
        startListening();
    }

    return status;
}