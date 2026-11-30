#include "PartSensor.h"

namespace {
const uint32_t kPollMs = 5;
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
}  // namespace

void PartSensor::begin(int pin, uint32_t debounceMs) {
    pin_ = pin;
    debounceMs_ = debounceMs;
    pinMode(pin_, INPUT_PULLUP);
    xTaskCreatePinnedToCore(taskEntry, "partsensor", 2048, this, 2, nullptr, 1);
}

bool PartSensor::present() { return stable_; }

bool PartSensor::takeArrival() {
    portENTER_CRITICAL(&g_mux);
    const bool a = arrival_;
    arrival_ = false;
    portEXIT_CRITICAL(&g_mux);
    return a;
}

void PartSensor::taskEntry(void *self) { static_cast<PartSensor *>(self)->taskLoop(); }

void PartSensor::taskLoop() {
    bool lastRaw = false;
    uint32_t lastChangeMs = millis();
    bool armed = true;  // must see "clear" before the next detection
    for (;;) {
        const bool raw = digitalRead(pin_) == LOW;
        const uint32_t now = millis();
        if (raw != lastRaw) {
            lastRaw = raw;
            lastChangeMs = now;
        }
        if (now - lastChangeMs >= debounceMs_ && stable_ != raw) {
            stable_ = raw;
            if (!raw) {
                armed = true;
            } else if (armed) {
                armed = false;
                portENTER_CRITICAL(&g_mux);
                arrival_ = true;
                portEXIT_CRITICAL(&g_mux);
                Serial.printf("[%lu] Part sensor: part arrived\n", (unsigned long)now);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(kPollMs));
    }
}
