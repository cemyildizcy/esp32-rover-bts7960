#include <assert.h>
#include "../arduino_ide/esp32_rover_serial_sensors/compass_status.h"

int main() {
    assert(!qmcSampleUsable(0x00)); // no fresh data
    assert(qmcSampleUsable(0x01)); // DRDY
    assert(!qmcSampleUsable(0x03)); // DRDY + overflow
    assert(qmcSampleUsable(0x05)); // DRDY + data overrun: newest sample is valid
    assert(!qmcSampleUsable(0x04)); // DOR without a current sample
}
