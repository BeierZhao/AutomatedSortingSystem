#include "ArmMachine.h"

#include <math.h>

using namespace arm;

struct ArmMachine::Lock {
    explicit Lock(SemaphoreHandle_t m) : m_(m) { xSemaphoreTake(m_, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(m_); }
    SemaphoreHandle_t m_;
};

const char *opResultText(OpResult r) {
    switch (r) {
        case OpResult::kSuccess: return "success";
        case OpResult::kInvalid: return "invalid";
        default: return "rejected";
    }
}

const char *machineModeText(MachineMode m) {
    switch (m) {
        case MachineMode::kIdle: return "idle";
        case MachineMode::kAuto: return "auto";
        case MachineMode::kManual: return "manual";
        default: return "stop";
    }
}

void ArmMachine::begin(const ArmConfig &cfg, const MachineOptions &opts) {
    cfg_ = cfg;
    opts_ = opts;
    mutex_ = xSemaphoreCreateMutex();
}

void ArmMachine::setStatus(const char *s, bool forceReport) {
    const bool changed = status_ != s;
    status_ = s;
    if ((changed || forceReport) && statusFn_) statusFn_(s);
}

bool ArmMachine::movesTcp(const JointAngles &from, const JointAngles &to) const {
    for (int j = kBase; j <= kElbow; j++) {
        if (fabsf(from.q[j] - to.q[j]) > 0.01f) return true;
    }
    return false;
}

bool ArmMachine::commandRunning() {
    return driver_.commandPending() || (aux_ && aux_->busy());
}

void ArmMachine::stopAll() {
    driver_.stop();
    if (aux_) aux_->stop();
}

bool ArmMachine::idleLocked() const {
    return permit_ && !manual_ && !auto_ && !recovering_;
}

bool ArmMachine::sequenceLocked(bool recovery) const {
    return permit_ && !manual_ && (recovery ? recovering_ : auto_);
}

void ArmMachine::enterStopLocked(bool forceReport) {
    permit_ = false;
    auto_ = false;
    recovering_ = false;
    stopAll();  // a running command is answered "rejected"
    setStatus(status_text::kStop, forceReport);
}

OpResult ArmMachine::armMoveLocked(float x, float y, float z, DoneFn done) {
    if (tcpBlocked_ || commandRunning()) return OpResult::kRejected;

    const JointAngles now = driver_.current();
    JointAngles target;
    if (inverseKinematics(cfg_, x, y, z, now.q[kWrist], target) != kIkOk) {
        return OpResult::kInvalid;
    }

    // Wrist: face the horizontal direction of travel. A purely vertical
    // move has no such direction, so the wrist stays where it is.
    float heading = 0.0f;
    const float *headingPtr = nullptr;
    if (opts_.wristFollowsTravel) {
        const Pose from = forwardKinematics(cfg_, now);
        const float dx = x - from.x;
        const float dy = y - from.y;
        if (dx * dx + dy * dy > 1.0f) {
            heading = atan2f(dy, dx) * 180.0f / (float)M_PI;
            headingPtr = &heading;
        }
    }

    const bool started = driver_.startMove(
        target,
        [done](bool completed) {
            if (done) done(completed ? OpResult::kSuccess : OpResult::kRejected);
        },
        headingPtr);
    return started ? OpResult::kPending : OpResult::kRejected;
}

OpResult ArmMachine::jointsMoveLocked(const JointAngles &target, DoneFn done) {
    if (commandRunning()) return OpResult::kRejected;
    if (checkJoints(cfg_, target) != kIkOk) return OpResult::kInvalid;
    if (tcpBlocked_ && movesTcp(driver_.current(), target)) return OpResult::kRejected;
    const bool started = driver_.startMove(target, [done](bool completed) {
        if (done) done(completed ? OpResult::kSuccess : OpResult::kRejected);
    });
    return started ? OpResult::kPending : OpResult::kRejected;
}

// ---------------- Remote commands ----------------

OpResult ArmMachine::setArmPosition(float x, float y, float z, DoneFn done) {
    Lock lock(mutex_);
    if (!idleLocked()) return OpResult::kRejected;
    return armMoveLocked(x, y, z, std::move(done));
}

OpResult ArmMachine::setJointPosition(int jointNumber, float angle, DoneFn done) {
    Lock lock(mutex_);
    if (!idleLocked() || commandRunning()) return OpResult::kRejected;

    const int joint = jointNumber - 1;
    // Assumption: a joint number that does not exist is "invalid".
    if (joint < 0 || joint >= kJointCount) return OpResult::kInvalid;
    if (checkJoint(cfg_, joint, angle) != kIkOk) return OpResult::kInvalid;
    if (tcpBlocked_ && joint != kWrist) return OpResult::kRejected;

    JointAngles target = driver_.current();
    target.q[joint] = angle;
    return jointsMoveLocked(target, std::move(done));
}

void ArmMachine::setRunningPermit(bool permit) {
    Lock lock(mutex_);
    if (manual_) return;  // the permit is 0 in manual mode and stays so
    if (!permit) {
        enterStopLocked(false);
        return;
    }
    if (permit_) return;  // already IDLE, AUTO or recovering
    if (permitGuard_ && !permitGuard_()) {
        // An alarm is still active: the permit is reset at once.
        setStatus(status_text::kStop, true);
        return;
    }
    permit_ = true;
    if (recoverFn_) {
        recovering_ = true;  // status stays "stop" until finishRecovery()
        recoverFn_();
    } else {
        setStatus(status_text::kIdle);
    }
}

OpResult ArmMachine::startAux(const std::function<bool()> &start) {
    Lock lock(mutex_);
    if (!aux_ || !idleLocked() || commandRunning()) return OpResult::kRejected;
    return start() ? OpResult::kPending : OpResult::kRejected;
}

// ---------------- Automatic sequence ----------------

bool ArmMachine::startAuto() {
    Lock lock(mutex_);
    if (!idleLocked() || commandRunning()) return false;
    auto_ = true;
    return true;
}

void ArmMachine::endAuto() {
    Lock lock(mutex_);
    if (!auto_) return;
    auto_ = false;
    setStatus(status_text::kIdle);
}

void ArmMachine::finishRecovery() {
    Lock lock(mutex_);
    if (!recovering_) return;
    recovering_ = false;
    setStatus(status_text::kIdle);
}

bool ArmMachine::autoActive() {
    Lock lock(mutex_);
    return sequenceLocked(false);
}

bool ArmMachine::recoveryActive() {
    Lock lock(mutex_);
    return sequenceLocked(true);
}

void ArmMachine::setAutoStatus(const char *status) {
    Lock lock(mutex_);
    if (auto_ && permit_ && !manual_) setStatus(status);
}

OpResult ArmMachine::autoMoveTo(float x, float y, float z, DoneFn done) {
    Lock lock(mutex_);
    if (!sequenceLocked(false)) return OpResult::kRejected;
    return armMoveLocked(x, y, z, std::move(done));
}

OpResult ArmMachine::autoMoveJoints(const JointAngles &target, DoneFn done, bool recovery) {
    Lock lock(mutex_);
    if (!sequenceLocked(recovery)) return OpResult::kRejected;
    return jointsMoveLocked(target, std::move(done));
}

OpResult ArmMachine::autoStartAux(const std::function<bool()> &start) {
    Lock lock(mutex_);
    if (!aux_ || !sequenceLocked(false) || commandRunning()) return OpResult::kRejected;
    return start() ? OpResult::kPending : OpResult::kRejected;
}

// ---------------- Read-back ----------------

Pose ArmMachine::currentPose() { return forwardKinematics(cfg_, driver_.current()); }

JointAngles ArmMachine::currentJoints() { return driver_.current(); }

const char *ArmMachine::status() {
    Lock lock(mutex_);
    return status_;
}

MachineMode ArmMachine::mode() {
    Lock lock(mutex_);
    if (manual_) return MachineMode::kManual;
    if (!permit_ || recovering_) return MachineMode::kStop;
    return auto_ ? MachineMode::kAuto : MachineMode::kIdle;
}

bool ArmMachine::recovering() {
    Lock lock(mutex_);
    return recovering_;
}

bool ArmMachine::permit() {
    Lock lock(mutex_);
    return permit_;
}

bool ArmMachine::manual() {
    Lock lock(mutex_);
    return manual_;
}

bool ArmMachine::tcpBlocked() {
    Lock lock(mutex_);
    return tcpBlocked_;
}

bool ArmMachine::manualTcpBlocked() {
    Lock lock(mutex_);
    return tcpBlocked_ && !opts_.manualIgnoresInterlocks;
}

// ---------------- Engineering parameters ----------------

namespace {
// Sets one joint's limits in `c`. The limits must map to servo commands of
// 0 to 180.
const char *applyLimits(ArmConfig &c, int joint, float physMin, float physMax) {
    if (joint < 0 || joint >= kJointCount) return "joint must be 1 to 4";
    if (!(physMin < physMax)) return "min must be below max";
    const float s1 = physToServo(c, joint, physMin);
    const float s2 = physToServo(c, joint, physMax);
    const float sLo = fminf(s1, s2), sHi = fmaxf(s1, s2);
    if (sLo < 0.0f || sHi > 180.0f) return "limits map outside servo 0 to 180";
    JointConfig &jc = c.joint[joint];
    jc.physMin = physMin;
    jc.physMax = physMax;
    jc.servoMin = sLo;
    jc.servoMax = sHi;
    return nullptr;
}
}  // namespace

const char *ArmMachine::setJointLimits(int joint, float physMin, float physMax) {
    Lock lock(mutex_);
    ArmConfig c = cfg_;
    if (const char *err = applyLimits(c, joint, physMin, physMax)) return err;
    if (c.home.q[joint] < physMin || c.home.q[joint] > physMax) {
        return "home is outside the new limits, change HOME first";
    }
    cfg_ = c;
    driver_.updateLimitsAndHome(cfg_);
    return nullptr;
}

const char *ArmMachine::setArmParams(const float physMin[kJointCount],
                                     const float physMax[kJointCount], const JointAngles &home) {
    Lock lock(mutex_);
    ArmConfig c = cfg_;
    for (int j = 0; j < kJointCount; j++) {
        if (const char *err = applyLimits(c, j, physMin[j], physMax[j])) return err;
    }
    if (checkJoints(c, home) != kIkOk) return "home is outside the joint limits";
    c.home = home;
    cfg_ = c;
    driver_.updateLimitsAndHome(cfg_);
    return nullptr;
}

const char *ArmMachine::setHome(const JointAngles &home) {
    Lock lock(mutex_);
    if (checkJoints(cfg_, home) != kIkOk) return "home is outside the joint limits";
    cfg_.home = home;
    driver_.updateLimitsAndHome(cfg_);
    return nullptr;
}

// ---------------- Local inputs ----------------

void ArmMachine::toggleManual() {
    Lock lock(mutex_);
    stopAll();
    // The permit is 0 in manual mode and after it, so the machine ends in
    // STOP.
    permit_ = false;
    auto_ = false;
    recovering_ = false;
    if (!manual_) {
        manual_ = true;
        setStatus(status_text::kManual);
    } else {
        manual_ = false;
        setStatus(status_text::kStop);
    }
}

bool ArmMachine::manualStreamTo(const JointAngles &target) {
    Lock lock(mutex_);
    if (!manual_) return false;
    if (tcpBlocked_ && !opts_.manualIgnoresInterlocks && movesTcp(driver_.current(), target)) {
        return false;
    }
    return driver_.streamTo(target);
}

void ArmMachine::obstacleStop() {
    Lock lock(mutex_);
    if (manual_) {
        // Status stays "manual".
        if (!opts_.manualIgnoresInterlocks) stopAll();
        return;
    }
    enterStopLocked(true);
}

void ArmMachine::setTcpBlocked(bool blocked) {
    Lock lock(mutex_);
    tcpBlocked_ = blocked;
}

// ---------------- Commissioning console ----------------

OpResult ArmMachine::consoleJogTo(const JointAngles &target) {
    Lock lock(mutex_);
    if (checkJoints(cfg_, target) != kIkOk) return OpResult::kInvalid;
    if (manual_ || commandRunning()) return OpResult::kRejected;
    if (opts_.consoleJogOnlyInIdle && !idleLocked()) return OpResult::kRejected;
    if (tcpBlocked_ && movesTcp(driver_.current(), target)) return OpResult::kRejected;
    return driver_.streamTo(target) ? OpResult::kSuccess : OpResult::kRejected;
}

void ArmMachine::consoleStop() {
    Lock lock(mutex_);
    // Stopping the sequence or the recovery halfway leaves the machine in
    // no defined step, so that is a STOP.
    if (auto_ || recovering_) {
        enterStopLocked(true);
    } else {
        stopAll();
    }
}
