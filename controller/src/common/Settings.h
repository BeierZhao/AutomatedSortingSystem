// Network settings that can be changed without rebuilding.
//
// They are stored in the ESP32's flash (NVS) by the serial HMI panel. A
// value that was never stored falls back to include/NetConfig.h. A stored
// value is applied at once through the onApply() callback (NetApply.h:
// the SCADA receiver switches over, Wi-Fi reconnects).
#pragma once

#include <Arduino.h>
#include <functional>

struct DeviceSettings {
    String wifiSsid;
    String wifiPassword;
    String scadaHost;
    uint16_t scadaPort;
    // Paths on the SCADA receiver for the status (2.1), alarm (2.2) and
    // sorting result (2.3) reports, for example "/scada/report-current-status".
    String scadaStatusPath;
    String scadaAlarmPath;
    String scadaResultPath;
};

namespace settings {

// Reads the stored settings. Call once at the start of setup().
void load();

// The settings in use now (a copy). Changes whenever set() or clear()
// stores something.
DeviceSettings active();

// Called after set() stored a value (key in upper case: SSID, PASS,
// GWHOST, GWPORT, STPATH, ALPATH, SRPATH) or clear() ("ALL"), in the
// task that called them.
using ApplyFn = std::function<void(const char *key)>;
void onApply(ApplyFn fn);

// Stores one value. Keys: SSID, PASS, GWHOST, GWPORT, STPATH, ALPATH,
// SRPATH (case-insensitive). An empty STPATH, ALPATH or SRPATH forgets the
// stored path, so the NetConfig.h default is used again. Returns nullptr on success, or an
// error text.
const char *set(const char *key, const char *value);

// Forgets all stored values and applies the NetConfig.h defaults.
void clear();

}  // namespace settings
