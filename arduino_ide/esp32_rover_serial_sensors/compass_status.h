#ifndef EARENDIL_COMPASS_STATUS_H
#define EARENDIL_COMPASS_STATUS_H

#include <stdint.h>

// QMC5883L status: DRDY=bit0, OVL=bit1, DOR=bit2. DOR only reports skipped
// intermediate samples; the current sample remains usable when DRDY is set.
inline bool qmcSampleUsable(uint8_t status) {
    return (status & 0x01u) != 0 && (status & 0x02u) == 0;
}

#endif
