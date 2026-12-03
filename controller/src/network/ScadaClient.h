// Outbound queue for the /scada/... reports (interfaces 2.1 and 2.2).
//
// Reports are queued by any task and sent in order by one dedicated task,
// with retry and back-off. After the gateway was unreachable, the current
// status and every active alarm are sent again so the HMI resynchronises.
// When the queue is full the oldest status report is dropped. Alarm reports
// are never dropped.
#pragma once

#include <Arduino.h>
#include <deque>
#include <vector>

class ScadaClient {
public:
    // Starts the sender task. The host and the paths are copied. The paths
    // are where the status and alarm reports are POSTed on the receiver.
    void begin(const char *host, uint16_t port,
               const char *statusPath = "/scada/report-current-status",
               const char *alarmPath = "/scada/report-alarm");

    // Changes the receiver at run time. Queued reports (and the one being
    // retried) go to the new address, and the current status and every
    // active alarm are sent again so the new receiver is up to date.
    void setEndpoint(const char *host, uint16_t port, const char *statusPath,
                     const char *alarmPath);

    // 2.1 report current status. Never blocks.
    void reportStatus(const char *status);
    // 2.2 report alarm. Never blocks.
    void reportAlarm(const char *message, bool active);

    static const size_t kMaxQueue = 32;

private:
    enum class Kind : uint8_t { kStatus, kAlarm };
    struct Event {
        uint32_t seq;
        Kind kind;
        String text;  // status or alarm message
        bool active;  // alarm status
    };

    static void taskEntry(void *self);
    void taskLoop();
    void enqueueLocked(Kind kind, const String &text, bool active);
    void wake();
    bool send(const Event &e);

    // Guarded by mutex_.
    String host_;
    uint16_t port_ = 0;
    String statusPath_;
    String alarmPath_;
    SemaphoreHandle_t mutex_ = nullptr;
    TaskHandle_t task_ = nullptr;
    std::deque<Event> queue_;
    uint32_t nextSeq_ = 0;
    String currentStatus_;
    std::vector<String> activeAlarms_;
};
