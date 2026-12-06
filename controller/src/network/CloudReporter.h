// Pushes the arm pose (the four joint angles and the TCP) to the cloud twin
// page over HTTPS (cloud/ in the repository root, served by Cloudflare
// Pages at https://arm4dof-twin.pages.dev). The ESP32 connects out, so no port forwarding is needed.
//
// One low-priority task does all the network work. It sends when the joints
// moved (at most every kMinIntervalMs) and a heartbeat otherwise. A failed
// send is dropped: the next one carries the newer pose anyway. Nothing here
// ever waits on the arm or blocks the motion task.
#pragma once

#include <Arduino.h>

#include "ArmDriver.h"
#include "ArmMachine.h"

class CloudReporter {
public:
    // url: the POST endpoint, for example "https://arm4dof.pages.dev/api/pose".
    // token: sent as X-Device-Token (may be empty if the page has no token
    // set). An empty url disables reporting. Both strings are copied.
    void begin(ArmDriver &driver, ArmMachine &machine, const char *url, const char *token);

private:
    static const uint32_t kPollMs = 50;
    static const uint32_t kMinIntervalMs = 250;  // at most 4 reports/s while moving
    static const uint32_t kHeartbeatMs = 5000;   // keeps the page "online" while still
    static const uint32_t kRetryDelayMs = 2000;  // after a failed send
    static constexpr float kMinChangeDeg = 0.2f;

    static void taskEntry(void *self);
    void taskLoop();
    String poseJson(const arm::JointAngles &q, uint32_t nowMs);

    ArmDriver *driver_ = nullptr;
    ArmMachine *machine_ = nullptr;
    String url_;
    String token_;
};
