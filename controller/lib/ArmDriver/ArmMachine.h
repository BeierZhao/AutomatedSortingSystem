// Machine state on top of ArmDriver: running permit, mode, status, and the
// result rules of interfaces 4.2 / 4.3 / 4.4 / 4.5
// (docs/development_guide.md, section 4.4).
//
// Modes (sorting build, controller/README.md "State machine"):
//
//   STOP    permit = 0. Nothing moves. Entered at power-up, on permit 1 -> 0
//           and on any alarm (fault stop). permit = 1 leaves it, unless the
//           permit guard refuses: first the recovery runs (sorting: open
//           the gripper, move home), then the mode is IDLE.
//   IDLE    permit = 1, no sequence. Remote motion commands are accepted.
//   AUTO    the automatic sequence runs (startAuto()). Remote motion
//           commands are rejected; the sequence uses the auto*() calls.
//   MANUAL  joystick control. Entering it clears the permit, leaving it
//           ends in STOP.
//
// All methods are safe to call from any task. None of them blocks on motion.
// Callbacks (status, permit guard, recovery) run with the machine's mutex
// held, so they must not call back into the machine.
#pragma once

#include <Arduino.h>
#include <functional>

#include "ArmDriver.h"
#include "ArmKinematics.h"

// `operation result` of interfaces 4.2 and 4.3, plus kPending for "accepted,
// the result follows through the callback".
enum class OpResult { kSuccess, kInvalid, kRejected, kPending };

// Spec string for kSuccess / kInvalid / kRejected.
const char *opResultText(OpResult r);

// `status` values of interface 2.1 that the arm itself produces. The
// sequence steps ("moving conveyor", ...) are set by the sequence control.
namespace status_text {
constexpr const char *kStop = "stop";
constexpr const char *kIdle = "idle";
constexpr const char *kManual = "manual";
}  // namespace status_text

enum class MachineMode { kStop, kIdle, kAuto, kManual };
const char *machineModeText(MachineMode m);  // "stop", "idle", "auto", "manual"

// An extra motion axis driven by the project, for example the conveyor of
// the sorting build. It shares the arm's rules: one motion command at a
// time across the arm and the axis, and it stops whenever the arm stops.
class AuxAxis {
public:
    virtual ~AuxAxis() = default;
    // True while a command on this axis is running.
    virtual bool busy() = 0;
    // Stops at once. A running command is aborted and its completion
    // callback runs before stop() returns.
    virtual void stop() = 0;
};

struct MachineOptions {
    // On a set-arm-position move, turn the wrist toward the horizontal
    // direction of travel (the ultrasonic sensor faces where the arm goes).
    bool wristFollowsTravel = false;
    // Manual mode skips every interlock: the obstacle alarm neither freezes
    // nor blocks the joystick (sorting build). Otherwise an obstacle
    // freezes the arm in manual mode too and blocks TCP motion (arm4dof).
    bool manualIgnoresInterlocks = false;
    // Serial jogs only in IDLE (sorting build: STOP means nothing moves).
    // Otherwise they work without the running permit (arm4dof).
    bool consoleJogOnlyInIdle = false;
};

class ArmMachine {
public:
    // Called exactly once after a kPending return, with kSuccess (arrived)
    // or kRejected (interrupted by an obstacle, an alarm, permit = false or
    // manual mode). Runs in the motion task or in the task that interrupted.
    using DoneFn = std::function<void(OpResult)>;
    using StatusFn = std::function<void(const char *status)>;
    // Asked before permit = 1 is granted. Return false to keep STOP (an
    // alarm that is still active).
    using PermitGuardFn = std::function<bool()>;
    // Called when permit = 1 was granted. The project then runs its
    // recovery with the auto*() calls and ends it with finishRecovery().
    using RecoverFn = std::function<void()>;

    explicit ArmMachine(ArmDriver &driver) : driver_(driver) {}

    void begin(const arm::ArmConfig &cfg, const MachineOptions &opts);
    // arm4dof form.
    void begin(const arm::ArmConfig &cfg, bool wristFollowsTravel) {
        MachineOptions o;
        o.wristFollowsTravel = wristFollowsTravel;
        begin(cfg, o);
    }

    // Called on every status change (and once for an obstacle stop).
    void onStatus(StatusFn fn) { statusFn_ = std::move(fn); }
    void setPermitGuard(PermitGuardFn fn) { permitGuard_ = std::move(fn); }
    // Without a recovery, permit = 1 goes straight to IDLE.
    void onRecover(RecoverFn fn) { recoverFn_ = std::move(fn); }

    // ---- Remote commands (HTTP), accepted in IDLE only ----
    OpResult setArmPosition(float x, float y, float z, DoneFn done);
    OpResult setJointPosition(int jointNumber, float angle, DoneFn done);
    void setRunningPermit(bool permit);

    // ---- Extra axis (sorting: conveyor) ----
    // Call before any command arrives.
    void attachAux(AuxAxis *aux) { aux_ = aux; }
    // Starts a remote command on the extra axis under the rules of 4.2 /
    // 4.3: kRejected outside IDLE or while any motion command (arm or axis)
    // is running. Otherwise calls `start`, which returns false if the axis
    // refused the command, and answers kPending (the axis then reports the
    // result itself) or kRejected.
    OpResult startAux(const std::function<bool()> &start);

    // ---- Automatic sequence and recovery ----
    // IDLE -> AUTO. False outside IDLE or while a command runs.
    bool startAuto();
    // AUTO -> IDLE (the sequence ended normally).
    void endAuto();
    // Recovery after permit = 1 is done: -> IDLE.
    void finishRecovery();
    // True while AUTO runs. Turns false as soon as STOP, IDLE or MANUAL is
    // entered, so the sequence must give up.
    bool autoActive();
    // True while the recovery after permit = 1 may move the machine.
    bool recoveryActive();
    // Reports a sequence step through 2.1. Ignored outside AUTO.
    void setAutoStatus(const char *status);
    // Motion of the sequence. Same results as the remote commands, but
    // accepted only while autoActive() (recovery = false) or
    // recoveryActive() (recovery = true).
    OpResult autoMoveTo(float x, float y, float z, DoneFn done);
    OpResult autoMoveJoints(const arm::JointAngles &target, DoneFn done, bool recovery = false);
    OpResult autoStartAux(const std::function<bool()> &start);

    // ---- Read-back, never rejected ----
    arm::Pose currentPose();
    arm::JointAngles currentJoints();
    const char *status();
    MachineMode mode();
    bool recovering();
    bool permit();
    bool manual();
    bool tcpBlocked();
    // tcpBlocked() as the joystick must honour it.
    bool manualTcpBlocked();
    const arm::ArmConfig &config() const { return cfg_; }

    // ---- Engineering parameters (serial HMI) ----
    // Applied at once. Return nullptr or an error text.
    const char *setJointLimits(int joint, float physMin, float physMax);
    const char *setHome(const arm::JointAngles &home);
    // All limits and the home pose together (restoring defaults).
    const char *setArmParams(const float physMin[arm::kJointCount],
                             const float physMax[arm::kJointCount], const arm::JointAngles &home);

    // ---- Local inputs ----
    // Joystick: switches manual mode on and off.
    void toggleManual();
    // Joystick motion. Accepted only in manual mode.
    bool manualStreamTo(const arm::JointAngles &target);
    // Obstacle too close: freeze, clear the permit and report "stop". In
    // manual mode: freeze (arm4dof) or nothing (manualIgnoresInterlocks).
    void obstacleStop();
    // Any other alarm: same as obstacleStop().
    void faultStop() { obstacleStop(); }
    // While true, anything that moves the TCP (joints 1 to 3) is refused.
    // The wrist may still turn, so the sensor can be aimed away.
    void setTcpBlocked(bool blocked);

    // ---- Commissioning console (serial) ----
    // Local jog. Refused (kRejected) in manual mode, while a command is
    // running, if it would move the TCP while it is blocked, and outside
    // IDLE when consoleJogOnlyInIdle. kInvalid if outside the limits.
    OpResult consoleJogTo(const arm::JointAngles &target);
    // Serial STOP: stops the motion. During AUTO or the recovery it is a
    // STOP (permit = 0).
    void consoleStop();

private:
    struct Lock;
    void setStatus(const char *s, bool forceReport = false);
    bool movesTcp(const arm::JointAngles &from, const arm::JointAngles &to) const;
    // A motion command is running on the arm or on the extra axis.
    bool commandRunning();
    void stopAll();
    bool idleLocked() const;
    bool sequenceLocked(bool recovery) const;
    OpResult armMoveLocked(float x, float y, float z, DoneFn done);
    OpResult jointsMoveLocked(const arm::JointAngles &target, DoneFn done);
    void enterStopLocked(bool forceReport);

    ArmDriver &driver_;
    arm::ArmConfig cfg_;
    MachineOptions opts_;
    SemaphoreHandle_t mutex_ = nullptr;
    AuxAxis *aux_ = nullptr;
    StatusFn statusFn_;
    PermitGuardFn permitGuard_;
    RecoverFn recoverFn_;
    const char *status_ = status_text::kStop;
    bool permit_ = false;
    bool manual_ = false;
    bool auto_ = false;
    bool recovering_ = false;
    bool tcpBlocked_ = false;
};
