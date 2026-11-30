#include "NetApply.h"

#include <string.h>

#include "ControllerApi.h"
#include "Settings.h"

namespace {
// The panel stores host, port and paths one after the other: switch once.
const uint32_t kScadaDebounceMs = 300;
const uint32_t kWifiDebounceMs = 1500;
const uint32_t kBitScada = 1;
const uint32_t kBitWifi = 2;

ScadaClient *g_scada = nullptr;
TaskHandle_t g_task = nullptr;

void applyScada() {
    const DeviceSettings s = settings::active();
    g_scada->setEndpoint(s.scadaHost.c_str(), s.scadaPort, s.scadaStatusPath.c_str(),
                         s.scadaAlarmPath.c_str(), s.scadaResultPath.c_str());
}

void applyWifi() {
    const DeviceSettings s = settings::active();
    Serial.printf("[%lu] Wi-Fi reconnecting to \"%s\"\n", millis(), s.wifiSsid.c_str());
    wifiReconnect(s.wifiSsid.c_str(), s.wifiPassword.c_str());
}

bool due(TickType_t at, TickType_t now) { return (int32_t)(now - at) >= 0; }

// Waits for change notifications and applies each kind once it has been
// quiet for its debounce time.
void taskLoop(void *) {
    uint32_t pending = 0;
    TickType_t scadaAt = 0, wifiAt = 0;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = portMAX_DELAY;
        if (pending & kBitScada) wait = min(wait, due(scadaAt, now) ? 0 : scadaAt - now);
        if (pending & kBitWifi) wait = min(wait, due(wifiAt, now) ? 0 : wifiAt - now);

        uint32_t bits = 0;
        if (xTaskNotifyWait(0, UINT32_MAX, &bits, wait) == pdTRUE) {
            now = xTaskGetTickCount();
            if (bits & kBitScada) scadaAt = now + pdMS_TO_TICKS(kScadaDebounceMs);
            if (bits & kBitWifi) wifiAt = now + pdMS_TO_TICKS(kWifiDebounceMs);
            pending |= bits;
            continue;
        }
        now = xTaskGetTickCount();
        if ((pending & kBitScada) && due(scadaAt, now)) {
            pending &= ~kBitScada;
            applyScada();
        }
        if ((pending & kBitWifi) && due(wifiAt, now)) {
            pending &= ~kBitWifi;
            applyWifi();
        }
    }
}

bool isOneOf(const char *key, const char *const *list) {
    for (; *list; list++) {
        if (strcmp(key, *list) == 0) return true;
    }
    return false;
}
}  // namespace

namespace netapply {

void begin(ScadaClient &scada) {
    g_scada = &scada;
    xTaskCreatePinnedToCore(taskLoop, "netApply", 4096, nullptr, 1, &g_task, 0);
    settings::onApply([](const char *key) {
        static const char *const kScadaKeys[] = {"GWHOST", "GWPORT", "STPATH", "ALPATH",
                                                 "SRPATH", "ALL",    nullptr};
        static const char *const kWifiKeys[] = {"SSID", "PASS", "ALL", nullptr};
        uint32_t bits = 0;
        if (isOneOf(key, kScadaKeys)) bits |= kBitScada;
        if (isOneOf(key, kWifiKeys)) bits |= kBitWifi;
        if (bits) xTaskNotify(g_task, bits, eSetBits);
    });
}

}  // namespace netapply
