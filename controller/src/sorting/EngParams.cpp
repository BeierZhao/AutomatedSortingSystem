#include "EngParams.h"

#include <Preferences.h>

#include "SortingConfig.h"

using namespace arm;

namespace {
const char *const kNamespace = "engcfg";
SemaphoreHandle_t g_mutex = nullptr;
EngParams g_current;
uint32_t g_activeBaud = sorting::kSerialBaud;

struct Lock {
    Lock() { xSemaphoreTake(g_mutex, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(g_mutex); }
};

// Every store opens the namespace read-write and closes it again.
struct Prefs {
    Prefs() { p.begin(kNamespace, false); }
    ~Prefs() { p.end(); }
    Preferences p;
};

float getF(Preferences &p, const char *key, float fallback) {
    return p.isKey(key) ? p.getFloat(key, fallback) : fallback;
}
uint32_t getU(Preferences &p, const char *key, uint32_t fallback) {
    return p.isKey(key) ? p.getUInt(key, fallback) : fallback;
}
String getS(Preferences &p, const char *key, const char *fallback) {
    return p.isKey(key) ? p.getString(key, fallback) : String(fallback);
}
}  // namespace

namespace eng {

void load(const ArmConfig &defaults) {
    if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
    EngParams e;
    e.gripOpenDeg = sorting::kGripperOpenDeg;
    e.gripClosedDeg = sorting::kGripperClosedDeg;
    for (int j = 0; j < kJointCount; j++) {
        e.limMin[j] = defaults.joint[j].physMin;
        e.limMax[j] = defaults.joint[j].physMax;
    }
    e.home = defaults.home;
    e.approachMm = sorting::kApproachHeightMm;
    e.feedMaxMm = sorting::kFeedMaxDistanceMm;
    e.visionHost = sorting::kVisionHost;
    e.visionPort = sorting::kVisionPort;
    e.visionPath = sorting::kVisionPath;
    e.visionTimeoutMs = sorting::kVisionTimeoutMs;
    e.baud = sorting::kSerialBaud;

    Prefs prefs;
    Preferences &p = prefs.p;
    e.gripOpenDeg = getF(p, "gopen", e.gripOpenDeg);
    e.gripClosedDeg = getF(p, "gclose", e.gripClosedDeg);
    if (p.isKey("lim") && p.getBytesLength("lim") == sizeof(float) * 2 * kJointCount) {
        float lim[2 * kJointCount];
        p.getBytes("lim", lim, sizeof(lim));
        for (int j = 0; j < kJointCount; j++) {
            e.limMin[j] = lim[2 * j];
            e.limMax[j] = lim[2 * j + 1];
        }
    }
    if (p.isKey("home") && p.getBytesLength("home") == sizeof(e.home.q)) {
        p.getBytes("home", e.home.q, sizeof(e.home.q));
    }
    e.approachMm = getF(p, "appr", e.approachMm);
    e.feedMaxMm = (int32_t)getU(p, "feed", (uint32_t)e.feedMaxMm);
    e.visionHost = getS(p, "vhost", e.visionHost.c_str());
    e.visionPort = (uint16_t)getU(p, "vport", e.visionPort);
    e.visionPath = getS(p, "vpath", e.visionPath.c_str());
    e.visionTimeoutMs = getU(p, "vtmo", e.visionTimeoutMs);
    e.baud = getU(p, "baud", e.baud);

    Lock lock;
    g_current = e;
    // The baud rate of this boot; a later load() (PRM DEFAULT) keeps it.
    static bool first = true;
    if (first) g_activeBaud = e.baud;
    first = false;
}

EngParams current() {
    Lock lock;
    return g_current;
}

uint32_t activeBaud() { return g_activeBaud; }

void storeGripper(float openDeg, float closedDeg) {
    {
        Prefs prefs;
        prefs.p.putFloat("gopen", openDeg);
        prefs.p.putFloat("gclose", closedDeg);
    }
    Lock lock;
    g_current.gripOpenDeg = openDeg;
    g_current.gripClosedDeg = closedDeg;
}

void storeLimits(int joint, float physMin, float physMax) {
    if (joint < 0 || joint >= kJointCount) return;
    float lim[2 * kJointCount];
    {
        Lock lock;
        g_current.limMin[joint] = physMin;
        g_current.limMax[joint] = physMax;
        for (int j = 0; j < kJointCount; j++) {
            lim[2 * j] = g_current.limMin[j];
            lim[2 * j + 1] = g_current.limMax[j];
        }
    }
    Prefs prefs;
    prefs.p.putBytes("lim", lim, sizeof(lim));
}

void storeHome(const JointAngles &home) {
    {
        Prefs prefs;
        prefs.p.putBytes("home", home.q, sizeof(home.q));
    }
    Lock lock;
    g_current.home = home;
}

void storeApproach(float mm) {
    {
        Prefs prefs;
        prefs.p.putFloat("appr", mm);
    }
    Lock lock;
    g_current.approachMm = mm;
}

void storeFeedMax(int32_t mm) {
    {
        Prefs prefs;
        prefs.p.putUInt("feed", (uint32_t)mm);
    }
    Lock lock;
    g_current.feedMaxMm = mm;
}

void storeVisionHost(const String &host) {
    {
        Prefs prefs;
        prefs.p.putString("vhost", host);
    }
    Lock lock;
    g_current.visionHost = host;
}

void storeVisionPort(uint16_t port) {
    {
        Prefs prefs;
        prefs.p.putUInt("vport", port);
    }
    Lock lock;
    g_current.visionPort = port;
}

void storeVisionPath(const String &path) {
    {
        Prefs prefs;
        prefs.p.putString("vpath", path);
    }
    Lock lock;
    g_current.visionPath = path;
}

void storeVisionTimeout(uint32_t ms) {
    {
        Prefs prefs;
        prefs.p.putUInt("vtmo", ms);
    }
    Lock lock;
    g_current.visionTimeoutMs = ms;
}

void storeBaud(uint32_t baud) {
    {
        Prefs prefs;
        prefs.p.putUInt("baud", baud);
    }
    Lock lock;
    g_current.baud = baud;  // used from the next boot (activeBaud() unchanged)
}

void clear() {
    Prefs prefs;
    prefs.p.clear();
}

}  // namespace eng
