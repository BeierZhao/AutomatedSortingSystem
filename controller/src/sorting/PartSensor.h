// Part-at-dock sensor: KY-032 infrared obstacle sensor on the conveyor,
// output active low. Debounce and re-arm logic from the conveyor test
// sketch in "Conveyer System/ESP".
//
// Polled by its own task. For the sequence control (still to do): the
// "moving conveyor" step runs the belt until takeArrival() returns true.
#pragma once

#include <Arduino.h>

class PartSensor {
public:
    void begin(int pin, uint32_t debounceMs);

    // Debounced: true while something is in front of the sensor.
    bool present();

    // True once for each part that arrives: the sensor must have seen
    // "clear" again before the next part counts. Clears the flag.
    bool takeArrival();

private:
    static void taskEntry(void *self);
    void taskLoop();

    int pin_ = -1;
    uint32_t debounceMs_ = 30;
    volatile bool stable_ = false;
    volatile bool arrival_ = false;
};
