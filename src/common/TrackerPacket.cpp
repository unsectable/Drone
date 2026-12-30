#include "TrackerPacket.h"

#include <stdio.h>
#include <string.h>

void TrackerPacket::format(char *output, size_t outputSize) const {
    snprintf(output, outputSize, "%s,%u,%.6f,%.6f,%s,%u",
             node, fix, latitude, longitude, utcTime, reference);
}

// Anyone on our frequency can send us bytes, so reject anything malformed.
bool TrackerPacket::parse(const char *input, TrackerPacket &packet) {
    unsigned int fix;
    unsigned int reference;
    int end;  // %n stores how many characters were consumed

    // The text widths (11 and 27) leave room for each terminator.
    // The character lists keep commas and control characters out of the text.
    int fields = sscanf(input, "%11[A-Za-z0-9_-],%u,%lf,%lf,%27[0-9TZ:.-],%u%n",
                        packet.node, &fix, &packet.latitude, &packet.longitude,
                        packet.utcTime, &reference, &end);

    // end is only set if all six fields matched, so check fields first.
    if (fields != 6 || input[end] != '\0') {
        return false;
    }

    if (fix > 1 || reference >= TrackerConfig::REFERENCE_COUNT) {
        return false;
    }

    packet.fix = fix;
    packet.reference = reference;
    return true;
}
