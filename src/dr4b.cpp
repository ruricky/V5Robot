#include "dr4b.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "claw.h"

using namespace vex;

volatile bool dr4bIsMoving             = false;
bool          dr4bHomed                = false;
bool          dr4bBottomConfirmed      = false;
bool          dr4bInitializedInSession = false;
bool          dr4bIsHolding            = false; // True once hold is latched so stop(hold) is NOT re-called every 20 ms
double        currentDr4bCmdPct        = 0.0;   // Signed smoothed DR4B speed (+ = up, - = down)

// Software zero offsets: instant, zero-bus-latency zeroing that can never be dropped by V5 Smart Port init
static double dr4bLeftZeroDeg  = 0.0;
static double dr4bRightZeroDeg = 0.0;

bool dr4bDevicesInstalled() {
    return Dr4bLeftMotor.installed() && Dr4bRightMotor.installed();
}

double getDr4bLeftDeg() {
    return Dr4bLeftMotor.position(degrees) - dr4bLeftZeroDeg;
}

double getDr4bRightDeg() {
    return Dr4bRightMotor.position(degrees) - dr4bRightZeroDeg;
}

double getDr4bPositionDeg() {
    return (getDr4bLeftDeg() + getDr4bRightDeg()) / 2.0;
}

void setDr4bPositionDeg(double posDeg) {
    dr4bLeftZeroDeg  = Dr4bLeftMotor.position(degrees)  - posDeg;
    dr4bRightZeroDeg = Dr4bRightMotor.position(degrees) - posDeg;
}

void zeroDr4bHere() {
    setDr4bPositionDeg(0.0);
}

// The physical DR4B cannot legitimately travel below its bottom stop bar (0.0 deg).
// If both encoders drop below 0.0 (e.g. rubber bands held the lift slightly up at boot
// and it is now being lowered to the physical stop), shift both zero offsets equally so
// the position stays >= 0.0 while preserving Left-Right sync error.
void enforceDr4bBottomFloor() {
    if (!dr4bDevicesInstalled()) return;
    const double leftDeg  = getDr4bLeftDeg();
    const double rightDeg = getDr4bRightDeg();
    if (leftDeg < 0.0 && rightDeg < 0.0) {
        const double shift = (leftDeg > rightDeg) ? leftDeg : rightDeg; // negative, closer to 0
        dr4bLeftZeroDeg  += shift;
        dr4bRightZeroDeg += shift;
    }
}

void stopDr4b(brakeType mode) {
    Dr4bLeftMotor.stop(mode);
    Dr4bRightMotor.stop(mode);
    dr4bIsHolding = (mode == hold);
}

void spinDr4bSynced(directionType dir, double speedPercent) {
    dr4bIsHolding = false;

    const double diff       = getDr4bLeftDeg() - getDr4bRightDeg();
    const double sign       = (dir == forward) ? 1.0 : -1.0;
    const double maxTrim    = clampPercent(speedPercent * 0.30, 0.0, 15.0);
    const double syncOffset = clampPercent(sign * diff * DR4B_SYNC_KP, -maxTrim, maxTrim);

    const double leftSpeed  = clampPercent(speedPercent - syncOffset, 0.0, 100.0);
    const double rightSpeed = clampPercent(speedPercent + syncOffset, 0.0, 100.0);

    Dr4bLeftMotor.spin(dir, leftSpeed, percent);
    Dr4bRightMotor.spin(dir, rightSpeed, percent);
}

// Smoothly ramps currentDr4bCmdPct toward targetSignedPct (+ = up, - = down) to prevent jolts.
// Latches stopDr4b(hold) ONCE on stop instead of calling it every 20 ms (which resets V5 hold
// setpoints and lets fresh rubber bands creep one side higher than the other while idle).
void updateDr4bSmoothOutput(double targetSignedPct, double dtSec) {
    const double curAbs         = (currentDr4bCmdPct < 0.0) ? -currentDr4bCmdPct : currentDr4bCmdPct;
    const double tgtAbs         = (targetSignedPct   < 0.0) ? -targetSignedPct   : targetSignedPct;
    const bool   sameDir        = (currentDr4bCmdPct * targetSignedPct >= 0.0);
    const bool   isAccelerating = sameDir && (tgtAbs > curAbs);

    const double rate = isAccelerating ? DR4B_ACCEL_RATE_PCT_PER_SEC : DR4B_DECEL_RATE_PCT_PER_SEC;
    currentDr4bCmdPct = slewToward(currentDr4bCmdPct, targetSignedPct, rate * dtSec);

    const double outAbs = (currentDr4bCmdPct < 0.0) ? -currentDr4bCmdPct : currentDr4bCmdPct;
    if (outAbs < 2.0 && tgtAbs < 0.1) {
        currentDr4bCmdPct = 0.0;
        if (!dr4bIsHolding) {
            stopDr4b(DR4B_STOP_MODE);
        }
    } else if (currentDr4bCmdPct > 0.0) {
        spinDr4bSynced(forward, currentDr4bCmdPct);
    } else {
        spinDr4bSynced(reverse, -currentDr4bCmdPct);
    }
}

// Automatically lowers the DR4B evenly (synced) until BOTH motors rest firmly on the
// physical bottom stop bar, then zeros both encoders right there and latches hold once.
// Uses synced drive + 75% torque so fresh/strong rubber bands never stall one side higher.
void homeDr4bAtStartup() {
    if (!canRunDriverControl() || !dr4bDevicesInstalled()) {
        return;
    }

    if (!DR4B_AUTO_HOME_AT_STARTUP) {
        zeroDr4bHere();
        dr4bHomed         = true;
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
        showControllerLine(1, "DR4B: 0 (REST)");
        return;
    }

    dr4bIsMoving      = true;
    dr4bIsHolding     = false;
    currentDr4bCmdPct = 0.0;
    showControllerLine(1, "DR4B: HOMING...");

    // Zero encoders at level rest before lowering so synced homing keeps both sides dead-level
    zeroDr4bHere();

    Dr4bLeftMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);

    const double startTimeMs = Brain.Timer.time(msec);
    double lastLeftPos       = Dr4bLeftMotor.position(degrees);
    double lastRightPos      = Dr4bRightMotor.position(degrees);
    double lastPosCheckMs    = startTimeMs;
    double cmdSpeed          = 0.0;
    bool   homingCancelled   = false;
    bool   reachedStopBar    = false;

    const double accelStep = DR4B_ACCEL_RATE_PCT_PER_SEC * (CONTROL_LOOP_DELAY_MS / 1000.0);

    while (true) {
        if (!canRunDriverControl() || DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()) {
            homingCancelled = true;
            break;
        }

        if (!dr4bDevicesInstalled()) {
            stopDr4b(FAULT_STOP_MODE);
            homingCancelled = true;
            break;
        }

        // Smooth synced downward ramp so both sides stay level against fresh rubber bands
        cmdSpeed = slewToward(cmdSpeed, DR4B_HOMING_SPEED_PERCENT, accelStep);
        spinDr4bSynced(reverse, cmdSpeed);

        const double nowMs       = Brain.Timer.time(msec);
        const double curLeftPos  = Dr4bLeftMotor.position(degrees);
        const double curRightPos = Dr4bRightMotor.position(degrees);

        // Keep refreshing baseline during initial spin-up grace period so we never false-trigger mid-air
        if (nowMs - startTimeMs < DR4B_HOMING_GRACE_MS) {
            lastLeftPos    = curLeftPos;
            lastRightPos   = curRightPos;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= DR4B_HOMING_STALL_TIME_MS) {
            const double movedL    = curLeftPos  - lastLeftPos;
            const double movedR    = curRightPos - lastRightPos;
            const double movedLAbs = (movedL < 0.0) ? -movedL : movedL;
            const double movedRAbs = (movedR < 0.0) ? -movedR : movedR;

            if (movedLAbs < DR4B_HOMING_STALL_DEG && movedRAbs < DR4B_HOMING_STALL_DEG) {
                // Both sides have firmly reached the physical bottom stop bar
                reachedStopBar = true;
                break;
            }

            lastLeftPos    = curLeftPos;
            lastRightPos   = curRightPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= DR4B_HOMING_TIMEOUT_MS) {
            break;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    if (!homingCancelled) {
        // Use brake (not coast) briefly so gear preload relaxes without rubber bands bouncing
        // the lift up off the stop bar, then zero both encoders right on the stop bar and latch hold.
        stopDr4b(brake);
        wait(50, msec);
        zeroDr4bHere();
        dr4bHomed           = true;
        dr4bBottomConfirmed = reachedStopBar;
        currentDr4bCmdPct   = 0.0;
        showControllerLine(1, reachedStopBar ? "DR4B: 0 (ZEROED)" : "DR4B: HOME TMOUT");
    }

    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    stopDr4b(DR4B_STOP_MODE);

    dr4bIsMoving = false;
}

// Smoothly lowers the DR4B evenly to the physical bottom stop bar, confirms both motors
// have physically seated (using RAW encoder deltas), re-zeros both software offsets to 0.0 deg,
// and latches hold. Fast (~0.35s) if already resting on the bottom stop.
MoveResult lowerDr4bToBottomAndZero(bool isMacro) {
    if (!canRunDriverControl()) {
        return MoveResult::cancelled;
    }
    if (!dr4bDevicesInstalled()) {
        stopDr4b(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    dr4bIsHolding     = false;
    currentDr4bCmdPct = 0.0;

    Dr4bLeftMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);

    const double startTimeMs = Brain.Timer.time(msec);
    double lastLeftRaw       = Dr4bLeftMotor.position(degrees);
    double lastRightRaw      = Dr4bRightMotor.position(degrees);
    double lastPosCheckMs    = startTimeMs;
    double cmdSpeed          = 0.0;
    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double accelStep   = DR4B_ACCEL_RATE_PCT_PER_SEC * dtSec;

    MoveResult res = MoveResult::timedOut;

    while (true) {
        if (!canRunDriverControl() ||
            (isMacro && (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()))) {
            res = MoveResult::cancelled;
            break;
        }

        if (!dr4bDevicesInstalled()) {
            stopDr4b(FAULT_STOP_MODE);
            res = MoveResult::deviceDisconnected;
            break;
        }

        enforceDr4bBottomFloor();
        const double curPosDeg = getDr4bPositionDeg();

        // Smooth controlled descent: brisk while high, gentle cushion near bottom stop
        double targetSpeed = DR4B_RESET_DOWN_SPEED_PCT;
        if (curPosDeg < DR4B_SOFT_LIMIT_ZONE_DEG) {
            const double ratio = clampPercent(curPosDeg / DR4B_SOFT_LIMIT_ZONE_DEG, 0.0, 1.0);
            targetSpeed = DR4B_HOMING_BOTTOM_SPEED_PCT +
                          ratio * (DR4B_RESET_DOWN_SPEED_PCT - DR4B_HOMING_BOTTOM_SPEED_PCT);
        }

        cmdSpeed = slewToward(cmdSpeed, targetSpeed, accelStep);
        spinDr4bSynced(reverse, cmdSpeed);

        const double nowMs       = Brain.Timer.time(msec);
        const double curLeftRaw  = Dr4bLeftMotor.position(degrees);
        const double curRightRaw = Dr4bRightMotor.position(degrees);

        if (nowMs - startTimeMs < DR4B_BOTTOM_STALL_GRACE_MS) {
            lastLeftRaw    = curLeftRaw;
            lastRightRaw   = curRightRaw;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= DR4B_BOTTOM_STALL_TIME_MS) {
            const double movedL = curLeftRaw  - lastLeftRaw;
            const double movedR = curRightRaw - lastRightRaw;
            const double absL   = (movedL < 0.0) ? -movedL : movedL;
            const double absR   = (movedR < 0.0) ? -movedR : movedR;

            if (absL < DR4B_HOMING_STALL_DEG && absR < DR4B_HOMING_STALL_DEG) {
                res = MoveResult::reachedTarget;
                break;
            }

            lastLeftRaw    = curLeftRaw;
            lastRightRaw   = curRightRaw;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= DR4B_RESET_TIMEOUT_MS) {
            res = MoveResult::timedOut;
            break;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);

    if (res == MoveResult::reachedTarget) {
        // Brief brake so gear windup settles without rubber bands lifting off the stop bar
        stopDr4b(brake);
        wait(40, msec);
        zeroDr4bHere();
        dr4bBottomConfirmed = true;
        dr4bHomed           = true;
        currentDr4bCmdPct   = 0.0;
        stopDr4b(DR4B_STOP_MODE);
    } else if (res == MoveResult::cancelled) {
        currentDr4bCmdPct = 0.0;
        if (!canRunDriverControl()) {
            stopDr4b(FAULT_STOP_MODE);
        }
    } else {
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
    }

    return res;
}

void Dr4bMoveController::init(double target,
                              double maxUp,
                              double maxDown,
                              double tolDeg,
                              int    settle,
                              int    timeout,
                              bool   oneWayUp,
                              bool   isAuton) {
    targetDeg         = clampPercent(target, 0.0, DR4B_MAX_LIMIT_DEG);
    maxUpPct          = maxUp;
    maxDownPct        = maxDown;
    toleranceDeg      = tolDeg;
    settleMs          = settle;
    timeoutMs         = timeout;
    stopAtOrAbove     = oneWayUp;
    autonMode         = isAuton;

    startTimeMs       = Brain.Timer.time(msec);
    const double rawAvg = (Dr4bLeftMotor.position(degrees) + Dr4bRightMotor.position(degrees)) / 2.0;
    prevPos           = rawAvg;
    filteredVelDegSec = 0.0;
    lastStallPos      = rawAvg;
    lastStallCheckMs  = startTimeMs;
    integralTerm      = 0.0;
    cmdMagPct         = 0.0;
    prevErrorSign     = 0;
    settledMs         = 0;
    done              = false;
    result            = MoveResult::reachedTarget;

    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
}

bool Dr4bMoveController::step(double dtSec) {
    if (done) return true;

    const bool modeAllowed = autonMode ? canRunAutonomous() : canRunDriverControl();
    if (!modeAllowed) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(FAULT_STOP_MODE);
        result = MoveResult::cancelled;
        done   = true;
        return true;
    }

    // Universal driver macro abort: L1 or R1 immediately hands control back smoothly
    if (!autonMode && (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing())) {
        result = MoveResult::cancelled;
        done   = true;
        return true;
    }

    if (!dr4bDevicesInstalled()) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(FAULT_STOP_MODE);
        result = MoveResult::deviceDisconnected;
        done   = true;
        return true;
    }

    enforceDr4bBottomFloor();

    const double nowMs      = Brain.Timer.time(msec);
    const double rawAvg     = (Dr4bLeftMotor.position(degrees) + Dr4bRightMotor.position(degrees)) / 2.0;
    const double currentPos = getDr4bPositionDeg();
    const double error      = targetDeg - currentPos;
    const double absError   = (error < 0.0) ? -error : error;

    // Low-pass filtered velocity on RAW average avoids zero-shift spikes & encoder step noise
    const double rawVel = (rawAvg - prevPos) / dtSec;
    filteredVelDegSec   = 0.78 * filteredVelDegSec + 0.22 * rawVel;
    const double absVel = (filteredVelDegSec < 0.0) ? -filteredVelDegSec : filteredVelDegSec;

    // Fast one-way upward hop (Macro XX): latch hold the moment we reach/clear target
    if (stopAtOrAbove && currentPos >= targetDeg - toleranceDeg) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
        result = MoveResult::reachedTarget;
        done   = true;
        return true;
    }

    // Bidirectional precision target completion (Macro A & Autonomous)
    if (!stopAtOrAbove && absError <= toleranceDeg) {
        currentDr4bCmdPct = 0.0;
        cmdMagPct         = 0.0;
        if (!dr4bIsHolding) {
            stopDr4b(DR4B_STOP_MODE);
        }
        settledMs += CONTROL_LOOP_DELAY_MS;
        if (settledMs >= settleMs) {
            result = MoveResult::reachedTarget;
            done   = true;
            return true;
        }
        prevPos = rawAvg;
        return false;
    }
    settledMs = 0;

    // Stall guard using RAW encoder delta (immune to floor zero-shifting)
    if (nowMs - startTimeMs < DR4B_PREC_STALL_GRACE_MS) {
        lastStallPos     = rawAvg;
        lastStallCheckMs = nowMs;
    } else if (nowMs - lastStallCheckMs >= DR4B_PREC_STALL_TIME_MS) {
        const double moved    = rawAvg - lastStallPos;
        const double movedAbs = (moved < 0.0) ? -moved : moved;

        if (((absError > toleranceDeg * 2.0) || (targetDeg <= 0.1 && currentPos <= 35.0)) &&
            movedAbs < STALL_POSITION_THRESHOLD_DEG) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(DR4B_STOP_MODE);
            if (targetDeg <= 0.1 && currentPos <= 35.0) {
                zeroDr4bHere();
                dr4bBottomConfirmed = true;
                result = MoveResult::reachedTarget;
            } else {
                result = MoveResult::timedOut;
            }
            done = true;
            return true;
        }

        lastStallPos     = rawAvg;
        lastStallCheckMs = nowMs;
    }

    if (nowMs - startTimeMs >= timeoutMs) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
        result = MoveResult::timedOut;
        done   = true;
        return true;
    }

    const bool goingUp   = (error > 0.0);
    const int  errorSign = goingUp ? 1 : -1;
    if (prevErrorSign != 0 && errorSign != prevErrorSign) {
        integralTerm = 0.0;
        cmdMagPct    = 0.0;
    }
    prevErrorSign = errorSign;

    // Smooth PID + upward gravity feedforward + velocity damping (lands crisply without overshoot)
    const double ffTerm = goingUp ? DR4B_PREC_UP_FF_PCT : 0.0;
    const double pTerm  = error * DR4B_PREC_KP;
    if (absError <= DR4B_PREC_INTEGRAL_ZONE && absVel < 40.0) {
        integralTerm = clampPercent(integralTerm + error * DR4B_PREC_KI * dtSec,
                                    -DR4B_PREC_INTEGRAL_MAX_PCT,
                                    DR4B_PREC_INTEGRAL_MAX_PCT);
    } else if (absError > DR4B_PREC_INTEGRAL_ZONE) {
        integralTerm = 0.0;
    }
    const double dTerm = -filteredVelDegSec * DR4B_PREC_KD;

    double desiredSigned = pTerm + ffTerm + integralTerm + dTerm;

    // Gentle minimum drive floor outside tolerance prevents stall without causing overshoot
    if (goingUp) {
        if (desiredSigned < DR4B_PREC_MIN_UP_PCT) {
            desiredSigned = DR4B_PREC_MIN_UP_PCT;
        }
        if (desiredSigned > maxUpPct) {
            desiredSigned = maxUpPct;
        }
    } else {
        if (desiredSigned > -DR4B_PREC_MIN_DOWN_PCT) {
            desiredSigned = -DR4B_PREC_MIN_DOWN_PCT;
        }
        if (desiredSigned < -maxDownPct) {
            desiredSigned = -maxDownPct;
        }
    }

    // Smooth acceleration takeoff and chatter-free deceleration (extra smooth in autonomous)
    const double desiredMag = (desiredSigned < 0.0) ? -desiredSigned : desiredSigned;
    if (autonMode) {
        const double accelStep = DR4B_AUTON_ACCEL_PCT_PER_SEC * dtSec;
        const double decelStep = DR4B_AUTON_DECEL_PCT_PER_SEC * dtSec;
        if (desiredMag > cmdMagPct) {
            const double startFloor = goingUp ? DR4B_AUTON_START_UP_PCT : DR4B_AUTON_START_DOWN_PCT;
            if (cmdMagPct < startFloor) {
                cmdMagPct = startFloor;
            }
            cmdMagPct = slewToward(cmdMagPct, desiredMag, accelStep);
        } else {
            cmdMagPct = slewToward(cmdMagPct, desiredMag, decelStep);
        }
    } else {
        const double accelStep = DR4B_MACRO_ACCEL_PCT_PER_SEC * dtSec;
        if (desiredMag > cmdMagPct) {
            const double breakaway = goingUp ? DR4B_PREC_MIN_UP_PCT : DR4B_PREC_MIN_DOWN_PCT;
            if (cmdMagPct < breakaway) {
                cmdMagPct = breakaway;
            }
            cmdMagPct = slewToward(cmdMagPct, desiredMag, accelStep);
        } else {
            cmdMagPct = desiredMag;
        }
    }

    currentDr4bCmdPct = goingUp ? cmdMagPct : -cmdMagPct;
    spinDr4bSynced(goingUp ? forward : reverse, cmdMagPct);

    prevPos = rawAvg;
    return false;
}

// Blocking precision DR4B move wrapper (used by Macro A and Autonomous)
MoveResult moveDr4bPrecision(double targetDegrees,
                             double maxUpPct,
                             double maxDownPct,
                             double toleranceDeg,
                             int    settleMs,
                             int    timeoutMs,
                             bool   isAuton) {
    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;
    Dr4bMoveController ctrl;
    ctrl.init(targetDegrees, maxUpPct, maxDownPct, toleranceDeg, settleMs, timeoutMs, false, isAuton);

    while (!ctrl.step(dtSec)) {
        if (isAuton) {
            maintainClawGrip();
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return ctrl.result;
}
