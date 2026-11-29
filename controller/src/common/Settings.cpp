#include "Settings.h"

#include <Preferences.h>

#if __has_include("NetConfig.h")
#include "NetConfig.h"
#else
#include "NetConfig.example.h"
#endif

// For NetConfig.h files made before the report paths existed.
#ifndef NET_SCADA_STATUS_PATH
#define NET_SCADA_STATUS_PATH "/scada/report-current-status"
#endif
#ifndef NET_SCADA_ALARM_PATH
#define NET_SCADA_ALARM_PATH "/scada/report-alarm"
#endif
#ifndef NET_SCADA_RESULT_PATH
#define NET_SCADA_RESULT_PATH "/scada/report-sorting-result"
#endif

namespace {
const char *const kNamespace = "armcfg";
// The serial console takes lines of up to 127 characters, "SET STPATH " included.
const size_t kMaxPathLength = 100;
DeviceSettings g_active;
SemaphoreHandle_t g_mutex = nullptr;
settings::ApplyFn g_apply;

struct Lock {
    Lock() { xSemaphoreTake(g_mutex, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(g_mutex); }
};

// A report path: starts with '/', printable ASCII, no spaces.
const char *checkPath(const char *value) {
    const size_t len = strlen(value);
    if (value[0] != '/') return "path must start with /";
    if (len > kMaxPathLength) return "path must be at most 100 characters";
    for (const char *c = value; *c; c++) {
        if (*c <= ' ' || *c > '~') return "path must not contain spaces or special characters";
    }
    return nullptr;
}

// Stores a path, or forgets it when `value` is empty.
const char *setPath(Preferences &prefs, const char *nvsKey, const char *value) {
    if (*value == '\0') {
        if (prefs.isKey(nvsKey)) prefs.remove(nvsKey);
        return nullptr;
    }
    const char *error = checkPath(value);
    if (!error) prefs.putString(nvsKey, value);
    return error;
}

// getString() logs an [E] line for a key that was never stored, and INFO
// reads the settings twice a second, so check for the key first.
String getStr(Preferences &prefs, const char *key, const char *fallback) {
    return prefs.isKey(key) ? prefs.getString(key, fallback) : String(fallback);
}

DeviceSettings read() {
    DeviceSettings s;
    Preferences prefs;
    // Read-write open, so the namespace is created on the first boot.
    prefs.begin(kNamespace, false);
    s.wifiSsid = getStr(prefs, "ssid", NET_WIFI_SSID);
    s.wifiPassword = getStr(prefs, "pass", NET_WIFI_PASSWORD);
    s.scadaHost = getStr(prefs, "gwhost", NET_SCADA_HOST);
    s.scadaPort = prefs.isKey("gwport") ? prefs.getUShort("gwport", NET_SCADA_PORT) : NET_SCADA_PORT;
    s.scadaStatusPath = getStr(prefs, "stpath", NET_SCADA_STATUS_PATH);
    s.scadaAlarmPath = getStr(prefs, "alpath", NET_SCADA_ALARM_PATH);
    s.scadaResultPath = getStr(prefs, "srpath", NET_SCADA_RESULT_PATH);
    prefs.end();
    return s;
}
}  // namespace

namespace settings {

void load() {
    if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
    const DeviceSettings s = read();
    Lock lock;
    g_active = s;
}

DeviceSettings active() {
    Lock lock;
    return g_active;
}

void onApply(ApplyFn fn) { g_apply = std::move(fn); }

namespace {
void reloadAndApply(const char *key) {
    load();
    if (g_apply) g_apply(key);
}
}  // namespace

const char *set(const char *key, const char *value) {
    const size_t len = strlen(value);
    Preferences prefs;
    const char *error = nullptr;
    prefs.begin(kNamespace, false);
    if (strcasecmp(key, "SSID") == 0) {
        if (len < 1 || len > 32) {
            error = "SSID must be 1 to 32 characters";
        } else {
            prefs.putString("ssid", value);
        }
    } else if (strcasecmp(key, "PASS") == 0) {
        // Empty = open network. WPA2 needs 8 to 63 characters.
        if (len != 0 && (len < 8 || len > 63)) {
            error = "password must be empty or 8 to 63 characters";
        } else {
            prefs.putString("pass", value);
        }
    } else if (strcasecmp(key, "GWHOST") == 0) {
        if (len < 1 || len > 63) {
            error = "gateway host must be 1 to 63 characters";
        } else {
            prefs.putString("gwhost", value);
        }
    } else if (strcasecmp(key, "GWPORT") == 0) {
        const long port = atol(value);
        if (port < 1 || port > 65535) {
            error = "gateway port must be 1 to 65535";
        } else {
            prefs.putUShort("gwport", (uint16_t)port);
        }
    } else if (strcasecmp(key, "STPATH") == 0) {
        error = setPath(prefs, "stpath", value);
    } else if (strcasecmp(key, "ALPATH") == 0) {
        error = setPath(prefs, "alpath", value);
    } else if (strcasecmp(key, "SRPATH") == 0) {
        error = setPath(prefs, "srpath", value);
    } else {
        error = "unknown key (use SSID, PASS, GWHOST, GWPORT, STPATH, ALPATH, SRPATH)";
    }
    prefs.end();
    if (!error) {
        char upper[8] = {};
        for (size_t i = 0; i < sizeof(upper) - 1 && key[i]; i++) upper[i] = (char)toupper(key[i]);
        reloadAndApply(upper);
    }
    return error;
}

void clear() {
    Preferences prefs;
    prefs.begin(kNamespace, false);
    prefs.clear();
    prefs.end();
    reloadAndApply("ALL");
}

}  // namespace settings
