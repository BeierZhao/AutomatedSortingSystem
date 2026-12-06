#include "CloudReporter.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <math.h>

namespace {
const uint32_t kTaskStack = 8192;  // TLS needs a deep stack
const UBaseType_t kTaskPriority = 1;
const uint16_t kHttpTimeoutMs = 4000;

float round1(float v) { return roundf(v * 10.0f) / 10.0f; }

float maxJointChange(const arm::JointAngles &a, const arm::JointAngles &b) {
    float d = 0.0f;
    for (int j = 0; j < arm::kJointCount; j++) d = fmaxf(d, fabsf(a.q[j] - b.q[j]));
    return d;
}
}  // namespace

void CloudReporter::begin(ArmDriver &driver, ArmMachine &machine, const char *url,
                          const char *token) {
    driver_ = &driver;
    machine_ = &machine;
    url_ = url ? url : "";
    token_ = token ? token : "";
    if (url_.isEmpty()) {
        Serial.println(F("Cloud twin: off (NET_CLOUD_URL is empty)"));
        return;
    }
    Serial.printf("Cloud twin: reporting to %s\n", url_.c_str());
    xTaskCreatePinnedToCore(taskEntry, "cloud", kTaskStack, this, kTaskPriority, nullptr,
                            tskNO_AFFINITY);
}

void CloudReporter::taskEntry(void *self) { static_cast<CloudReporter *>(self)->taskLoop(); }

String CloudReporter::poseJson(const arm::JointAngles &q, uint32_t nowMs) {
    const arm::Pose p = machine_->currentPose();
    JsonDocument doc;
    JsonArray qa = doc["q"].to<JsonArray>();
    for (int j = 0; j < arm::kJointCount; j++) qa.add(round1(q.q[j]));
    doc["x"] = round1(p.x);
    doc["y"] = round1(p.y);
    doc["z"] = round1(p.z);
    doc["uptime_ms"] = nowMs;
    String body;
    serializeJson(doc, body);
    return body;
}

void CloudReporter::taskLoop() {
    // Kept for the life of the task so the TLS connection is reused: a new
    // handshake costs about a second on the ESP32.
    WiFiClientSecure tls;
    // No certificate check: the data is not secret and the page only shows
    // it. Pin the Cloudflare root CA with tls.setCACert() to tighten this.
    tls.setInsecure();
    HTTPClient http;
    http.setReuse(true);
    http.setConnectTimeout(kHttpTimeoutMs);
    http.setTimeout(kHttpTimeoutMs);

    arm::JointAngles lastSent = {};
    bool haveSent = false;
    uint32_t lastSentAt = 0;
    uint32_t failures = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kPollMs));
        if (WiFi.status() != WL_CONNECTED) continue;

        const uint32_t now = millis();
        const uint32_t since = now - lastSentAt;
        const arm::JointAngles q = driver_->current();
        const bool moved = !haveSent || maxJointChange(q, lastSent) >= kMinChangeDeg;
        if (!(moved && since >= kMinIntervalMs) && since < kHeartbeatMs) continue;

        const String body = poseJson(q, now);
        int code = -1;
        if (http.begin(tls, url_)) {
            http.addHeader("Content-Type", "application/json");
            if (!token_.isEmpty()) http.addHeader("X-Device-Token", token_);
            code = http.POST(body);
            http.end();  // keeps the connection open (setReuse)
        }

        lastSentAt = millis();
        if (code == 200) {
            if (failures) Serial.printf("[%lu] Cloud twin: reachable again\n", lastSentAt);
            failures = 0;
            lastSent = q;
            haveSent = true;
        } else {
            // Log the first failure and then every 30th, not every one.
            if (failures % 30 == 0) {
                Serial.printf("[%lu] Cloud twin: send failed (%d %s)\n", lastSentAt, code,
                              code < 0 ? http.errorToString(code).c_str() : "HTTP");
            }
            failures++;
            tls.stop();  // start the next attempt on a fresh connection
            vTaskDelay(pdMS_TO_TICKS(kRetryDelayMs));
        }
    }
}
