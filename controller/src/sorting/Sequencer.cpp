#include "Sequencer.h"

#include <stdlib.h>

#include "EngParams.h"

using namespace arm;

namespace {
// Alarm texts of 2.2 (latched until the next permit = 1).
const char *const kAlarmVision = "Vision fault";
const char *const kAlarmPartId = "Part ID unreadable";
const char *const kAlarmNoRepo = "No repository for destination";
const char *const kAlarmUnreachable = "Target unreachable";
const char *const kAlarmNoDock = "Position config missing";
const char *const kAlarmMotion = "Sequence motion refused";

// 2.1 step names.
const char *const kStepConveyor = "moving conveyor";
const char *const kStepRead = "read label";
const char *const kStepTrajectory = "generate trajectory";
const char *const kStepPick = "pick up";
const char *const kStepPlace = "place";

struct Lock {
    explicit Lock(SemaphoreHandle_t m) : m_(m) { xSemaphoreTake(m_, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(m_); }
    SemaphoreHandle_t m_;
};

// A part ID read normally: an integer in the int32 range.
bool validPartId(const String &id) {
    if (id.length() == 0 || id.length() > 11) return false;
    const char *s = id.c_str();
    char *end = nullptr;
    const long long v = strtoll(s, &end, 10);
    if (end == s || *end != '\0') return false;
    for (const char *c = (*s == '-') ? s + 1 : s; *c; c++) {
        if (*c < '0' || *c > '9') return false;
    }
    return v >= INT32_MIN && v <= INT32_MAX;
}

bool reachable(const ArmConfig &cfg, float x, float y, float z) {
    JointAngles q;
    return inverseKinematics(cfg, x, y, z, 0.0f, q) == kIkOk;
}
}  // namespace

void Sequencer::begin(const Deps &deps) {
    d_ = deps;
    queue_ = xQueueCreate(4, sizeof(Request));
    doneSem_ = xSemaphoreCreateBinary();
    mutex_ = xSemaphoreCreateMutex();
    // Core 0: the HTTP client of the vision call blocks here, not in the
    // motion or web server tasks.
    xTaskCreatePinnedToCore(taskEntry, "sequence", 8192, this, 2, nullptr, 0);
}

void Sequencer::requestRecovery() {
    const Request r = Request::kRecover;
    xQueueSend(queue_, &r, 0);
}

bool Sequencer::start() {
    if (busy_) return false;
    if (!d_.machine->startAuto()) return false;
    busy_ = true;
    const Request r = Request::kAuto;
    xQueueSend(queue_, &r, 0);
    return true;
}

void Sequencer::clearLatchedAlarms() {
    std::vector<String> cleared;
    {
        Lock lock(mutex_);
        cleared.swap(latched_);
    }
    for (const String &m : cleared) {
        d_.scada->reportAlarm(m.c_str(), false);
        Serial.printf("[%lu] Alarm cleared: %s\n", millis(), m.c_str());
    }
}

void Sequencer::raiseAlarm(const char *message) {
    {
        Lock lock(mutex_);
        bool known = false;
        for (const String &m : latched_) known = known || m == message;
        if (!known) latched_.push_back(message);
    }
    Serial.printf("[%lu] ALARM: %s\n", millis(), message);
    d_.scada->reportAlarm(message, true);
    d_.machine->faultStop();
}

void Sequencer::info(JsonObject out) {
    Lock lock(mutex_);
    out["busy"] = (bool)busy_;
    out["sorted"] = sorted_;
    out["manual_parts"] = manualParts_;
    out["last_part"] = lastPart_;
    JsonArray alarms = out["alarms"].to<JsonArray>();
    for (const String &m : latched_) alarms.add(m);
}

// ---------------- Task ----------------

void Sequencer::taskEntry(void *self) { static_cast<Sequencer *>(self)->taskLoop(); }

void Sequencer::taskLoop() {
    for (;;) {
        Request r;
        if (xQueueReceive(queue_, &r, portMAX_DELAY) != pdTRUE) continue;
        if (r == Request::kRecover) {
            runRecovery();
        } else {
            runAuto();
            busy_ = false;
        }
    }
}

bool Sequencer::alive() {
    return recoveryRun_ ? d_.machine->recoveryActive() : d_.machine->autoActive();
}

OpResult Sequencer::waitOp(const std::function<OpResult(ArmMachine::DoneFn)> &start) {
    xSemaphoreTake(doneSem_, 0);  // forget a stale give
    const OpResult r = start([this](OpResult result) {
        doneResult_ = result;
        xSemaphoreGive(doneSem_);
    });
    if (r != OpResult::kPending) return r;
    // The machine calls `done` exactly once after kPending.
    xSemaphoreTake(doneSem_, portMAX_DELAY);
    return doneResult_;
}

bool Sequencer::moveTo(float x, float y, float z, const char *what) {
    if (!alive()) return false;
    Serial.printf("[%lu] SEQ move %s (%.1f, %.1f, %.1f)\n", millis(), what, x, y, z);
    const OpResult r = waitOp([&](ArmMachine::DoneFn done) {
        return d_.machine->autoMoveTo(x, y, z, done);
    });
    if (r == OpResult::kSuccess) return alive();
    if (r == OpResult::kInvalid) {
        raiseAlarm(kAlarmUnreachable);
    } else if (alive()) {
        raiseAlarm(kAlarmMotion);  // refused although AUTO still runs
    }
    return false;
}

bool Sequencer::moveHome() {
    if (!alive()) return false;
    const JointAngles home = d_.machine->config().home;
    const bool recovery = recoveryRun_;
    const OpResult r = waitOp([&](ArmMachine::DoneFn done) {
        return d_.machine->autoMoveJoints(home, done, recovery);
    });
    if (r == OpResult::kSuccess) return alive();
    if (alive()) raiseAlarm(kAlarmMotion);
    return false;
}

bool Sequencer::gripperTo(bool open) {
    if (!alive()) return false;
    if (open) {
        d_.gripper->open();
    } else {
        d_.gripper->close();
    }
    while (d_.gripper->busy()) {
        if (!alive()) {
            d_.gripper->hold();  // STOP keeps the gripper as it is
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return alive();
}

Sequencer::Feed Sequencer::feed() {
    if (!alive()) return Feed::kAborted;
    // A part already at the dock (left there, or arrived during the last
    // cycle) is taken without moving the belt.
    if (d_.sensor->present()) {
        d_.sensor->takeArrival();
        return Feed::kPart;
    }
    d_.sensor->takeArrival();  // forget an arrival that already left

    const int32_t maxMm = eng::current().feedMaxMm;
    Serial.printf("[%lu] SEQ feeding, up to %ld mm\n", millis(), (long)maxMm);
    xSemaphoreTake(doneSem_, 0);
    const OpResult r = d_.machine->autoStartAux([&]() {
        return d_.conveyor->start(true, (uint32_t)maxMm, [this](bool completed) {
            doneResult_ = completed ? OpResult::kSuccess : OpResult::kRejected;
            xSemaphoreGive(doneSem_);
        });
    });
    if (r != OpResult::kPending) {
        if (alive()) raiseAlarm(kAlarmMotion);
        return Feed::kAborted;
    }

    bool arrived = false;
    while (xSemaphoreTake(doneSem_, pdMS_TO_TICKS(10)) != pdTRUE) {
        if (!arrived && d_.sensor->takeArrival()) {
            arrived = true;
            d_.conveyor->stop();  // answers through the callback above
        }
    }
    if (!alive()) return Feed::kAborted;
    if (arrived) return Feed::kPart;
    return doneResult_ == OpResult::kSuccess ? Feed::kNoPart : Feed::kAborted;
}

void Sequencer::reportManual(const PartLabel &label) {
    SortingResult r;
    r.readingResult = label.readingResult;
    r.origin = label.origin;
    r.destination = label.destination;
    r.partId = label.partId;
    r.repository = "manual";
    r.sortingResult = false;
    d_.scada->reportSortingResult(r);
    Lock lock(mutex_);
    manualParts_++;
    lastPart_ = label.partId + " -> manual";
}

void Sequencer::failPart(const PartLabel &label, const char *alarm) {
    raiseAlarm(alarm);
    reportManual(label);
}

// ---------------- Recovery ----------------

void Sequencer::runRecovery() {
    recoveryRun_ = true;
    Serial.printf("[%lu] SEQ recovery: open gripper, move home\n", millis());
    if (gripperTo(true) && moveHome()) {
        d_.machine->finishRecovery();
        Serial.printf("[%lu] SEQ recovery done, IDLE\n", millis());
    }
    recoveryRun_ = false;
}

// ---------------- AUTO ----------------

void Sequencer::runAuto() {
    recoveryRun_ = false;
    Serial.printf("[%lu] SEQ AUTO started\n", millis());
    while (cycle()) {
    }
    Serial.printf("[%lu] SEQ AUTO ended, mode %s\n", millis(),
                  machineModeText(d_.machine->mode()));
}

bool Sequencer::cycle() {
    // Gripper open and arm home, so the dock is clear for the next part.
    if (!gripperTo(true) || !moveHome()) return false;

    d_.machine->setAutoStatus(kStepConveyor);
    switch (feed()) {
        case Feed::kAborted:
            return false;
        case Feed::kNoPart:
            Serial.printf("[%lu] SEQ no part within the feed distance\n", millis());
            d_.machine->endAuto();  // already home
            return false;
        case Feed::kPart:
            break;
    }

    d_.machine->setAutoStatus(kStepRead);
    PartLabel label;
    String error;
    const bool read = vision::readPartLabel(label, error);
    if (!alive()) return false;
    if (!read) {
        Serial.printf("[%lu] SEQ %s\n", millis(), error.c_str());
        label.readingResult = "fault";
        label.origin = label.destination = label.partId = "fault";
        failPart(label, kAlarmVision);
        return false;
    }
    if (label.readingResult == "fault") {
        failPart(label, kAlarmVision);
        return false;
    }
    if (!validPartId(label.partId)) {
        failPart(label, kAlarmPartId);
        return false;
    }

    d_.machine->setAutoStatus(kStepTrajectory);
    Point3 dock;
    if (!d_.positions->partDock(dock)) {
        failPart(label, kAlarmNoDock);
        return false;
    }
    // An unreadable or unknown destination goes to the repository mapped to
    // "none".
    String repo;
    Point3 target;
    const String &dest = label.destination;
    const bool cityRead = dest.length() > 0 && dest != "none" && dest != "fault";
    if (!(cityRead && d_.positions->repositoryFor(dest, repo, target))) {
        Serial.printf("[%lu] SEQ destination \"%s\" not mapped, using \"none\"\n", millis(),
                      dest.c_str());
        if (!d_.positions->repositoryFor("none", repo, target)) {
            failPart(label, kAlarmNoRepo);
            return false;
        }
    }
    const EngParams p = eng::current();
    const float a = p.approachMm;
    const ArmConfig &cfg = d_.machine->config();
    if (!reachable(cfg, dock.x, dock.y, dock.z) ||
        !reachable(cfg, dock.x, dock.y, dock.z + a) ||
        !reachable(cfg, target.x, target.y, target.z) ||
        !reachable(cfg, target.x, target.y, target.z + a)) {
        Serial.printf("[%lu] SEQ dock or %s (approach %.0f mm) not reachable\n", millis(),
                      repo.c_str(), a);
        failPart(label, kAlarmUnreachable);
        return false;
    }
    Serial.printf("[%lu] SEQ part %s -> %s\n", millis(), label.partId.c_str(), repo.c_str());

    d_.machine->setAutoStatus(kStepPick);
    if (!gripperTo(true) || !moveTo(dock.x, dock.y, dock.z + a, "above dock") ||
        !moveTo(dock.x, dock.y, dock.z, "dock") || !gripperTo(false) ||
        !moveTo(dock.x, dock.y, dock.z + a, "above dock")) {
        reportManual(label);
        return false;
    }

    d_.machine->setAutoStatus(kStepPlace);
    if (!moveTo(target.x, target.y, target.z + a, "above repository") ||
        !moveTo(target.x, target.y, target.z, "repository") || !gripperTo(true) ||
        !moveTo(target.x, target.y, target.z + a, "above repository")) {
        reportManual(label);
        return false;
    }

    SortingResult r;
    r.readingResult = label.readingResult;
    r.origin = label.origin;
    r.destination = label.destination;
    r.partId = label.partId;
    r.repository = repo;
    r.sortingResult = true;
    d_.scada->reportSortingResult(r);
    {
        Lock lock(mutex_);
        sorted_++;
        lastPart_ = label.partId + " -> " + repo;
    }
    return true;
}
