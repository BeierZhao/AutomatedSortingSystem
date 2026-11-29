// Joystick (20 Hz task). A long press of the SW button switches manual
// mode on or off; a short click in manual mode calls the click callback
// (sorting: gripper open / close). In manual mode the stick moves the TCP in
// world X-Y with Z held.
#pragma once

#include <Arduino.h>
#include <functional>

#include "ArmMachine.h"

class Joystick {
public:
    explicit Joystick(ArmMachine &machine) : machine_(machine) {}

    // Reads the stick centre, so the stick must be released at power-up.
    void begin(int vrxPin, int vryPin, int swPin);

    // Latest readings, refreshed at 20 Hz in every mode (for the HMI panel).
    struct Reading {
        int rawX, rawY;        // ADC counts, 0 to 4095
        int centreX, centreY;  // ADC counts measured at power-up
        float x, y;            // after centring, deadband and sign: -1 to +1
        bool pressed;          // SW, debounced
    };
    Reading reading() const { return reading_; }

    // Short click of SW while in manual mode. Runs in the joystick task.
    void onClick(std::function<void()> fn) { clickFn_ = std::move(fn); }

private:
    static void taskEntry(void *self);
    void taskLoop();
    float normalise(int raw, int centre) const;
    void manualStep(float vx, float vy, float dt);

    Reading reading_ = {0, 0, 2048, 2048, 0.0f, 0.0f, false};

    ArmMachine &machine_;
    int vrxPin_ = -1;
    int vryPin_ = -1;
    int swPin_ = -1;
    int centreX_ = 2048;
    int centreY_ = 2048;
    bool swStable_ = false;  // debounced "pressed"
    bool swLast_ = false;
    uint32_t swDownMs_ = 0;
    bool longFired_ = false;  // the current press already toggled manual mode
    std::function<void()> clickFn_;
    // Commanded TCP position in manual mode, mm.
    float x_ = 0.0f, y_ = 0.0f, z_ = 0.0f;
};
