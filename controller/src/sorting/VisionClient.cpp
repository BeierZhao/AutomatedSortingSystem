#include "VisionClient.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>

#include "EngParams.h"

namespace vision {

bool readPartLabel(PartLabel &out, String &error) {
    const EngParams p = eng::current();
    if (WiFi.status() != WL_CONNECTED) {
        error = "Wi-Fi not connected";
        return false;
    }
    const String url = "http://" + p.visionHost + ":" + String(p.visionPort) + p.visionPath;
    Serial.printf("[%lu] VISION -> %s\n", millis(), url.c_str());

    HTTPClient http;
    http.setConnectTimeout(3000);
    http.setTimeout(p.visionTimeoutMs);
    if (!http.begin(url)) {
        error = "bad vision URL " + url;
        return false;
    }
    http.addHeader("Content-Type", "application/json");
    const int code = http.POST("{}");
    if (code <= 0) {
        error = "vision request failed: " + HTTPClient::errorToString(code);
        http.end();
        return false;
    }
    const String body = http.getString();
    http.end();
    Serial.printf("[%lu] VISION <- %d %s\n", millis(), code, body.c_str());
    if (code != 200) {
        error = "vision answered HTTP " + String(code);
        return false;
    }

    JsonDocument doc;
    if (deserializeJson(doc, body) || !doc["reading_result"].is<const char *>() ||
        !doc["origin"].is<const char *>() || !doc["destination"].is<const char *>() ||
        !doc["part_id"].is<const char *>()) {
        error = "malformed vision answer";
        return false;
    }
    out.readingResult = doc["reading_result"].as<const char *>();
    out.origin = doc["origin"].as<const char *>();
    out.destination = doc["destination"].as<const char *>();
    out.partId = doc["part_id"].as<const char *>();
    return true;
}

}  // namespace vision
