#pragma once

#include "TrackerConfig.h"
#include <Arduino.h>

// Sent over the radio as "node,fix,lat,lon,utc,reference".
struct TrackerPacket {
    char node[TrackerConfig::NODE_NAME_SIZE]; // if resized, update %11 in
                                              // parse()
    uint8_t fix;
    double latitude;
    double longitude;
    char utcTime[TrackerConfig::UTC_TIME_SIZE];
    uint16_t reference;

    void format(char *output, size_t outputSize) const;
    static bool parse(const char *input, TrackerPacket &packet);
};
