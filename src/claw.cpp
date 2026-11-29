#include "claw.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "robot_macros.h"

using namespace vex;

TwoPositionToggle clawState(CLAW_OPEN_TARGET_DEG,
                            CLAW_MAX_CLOSE_DEG,
                            CLAW_STARTS_OPEN);

TwoPositionToggle rotationState(ROTATION_HOME_TARGET_DEG,
                                ROTATION_TURNED_TARGET_DEG,
                                ROTATION_STARTS_HOME);

volatile bool clawIsMoving          = false;
volatile bool rotationIsMoving      = false;
double        currentRotationCmdPct = 0.0; // Signed smoothed manual rotation speed (+ = right/fwd, - = left/rev)

// Active claw grip & thermal cooldown state
bool   clawActiveGripEnabled = false;
bool   clawInThermalCooldown = false;
bool   clawInPassiveHold     = false;
bool   clawRecinching        = false;
double clawTightestPosDeg    = 0.0;
double clawGripStartMs       = 0.0;
double clawRecinchStartMs    = 0.0;
double clawLastRecinchEndMs  = 0.0;

void resetClawGripState() {
    clawActiveGripEnabled = false;
    clawInThermalCooldown = false;
    clawInPassiveHold     = false;
    clawRecinching        = false;
}

double getClawPositionDeg() {
    return ClawMotor.position(degrees);
}

// Helper to finish gripping an object: applies a brief firm cinch to remove cone wiggle,
// then hands off to low-heat active preload (or safe cool hold if the 5.5W motor is hot).
MoveResult engageFirmClawGrip() {
    const double tempC = ClawMotor.temperature(temperatureUnits::celsius);

    if (tempC >= CLAW_TEMP_HOT_C) {
        ClawMotor.setMaxTorque(CLAW_HOT_HOLD_TORQUE_PCT, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        clawTightestPosDeg    = ClawMotor.position(degrees);
        clawGripStartMs       = Brain.Timer.time(msec);
        clawLastRecinchEndMs  = clawGripStartMs;
        clawActiveGripEnabled = true;
        clawInThermalCooldown = true;
        clawInPassiveHold     = true;
        clawRecinching        = false;
        return MoveResult::reachedTarget;
    }

    // Stage 1: Short efficient cinch pulse so cone seats tightly with minimal 5.5W heat
    const double cinchStartMs = Brain.Timer.time(msec);
    const double cinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_CINCH_VOLTS
                                                      : CLAW_CINCH_VOLTS;
    ClawMotor.setMaxTorque(CLAW_CINCH_TORQUE_PCT, percent);
    ClawMotor.spin(forward, cinchV, voltageUnits::volt);
    while (Brain.Timer.time(msec) - cinchStartMs < CLAW_CINCH_TIME_MS) {
        if (isClawMoveCancelled()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }
        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::deviceDisconnected;
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    // Brief gentle transition preload so gear backlash settles before latching cool V5 hold
    const double preloadV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                        : CLAW_HOLD_SQUEEZE_VOLTS;
    const int baseHoldTorque = autonActive ? AUTON_CLAW_HOLD_TORQUE_PCT
                                           : CLAW_PASSIVE_HOLD_TORQUE_PCT;
    const int holdTorque = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_HOLD_TORQUE_PCT
                                                       : baseHoldTorque;
    ClawMotor.setMaxTorque(holdTorque, percent);
    ClawMotor.spin(forward, preloadV, voltageUnits::volt);
    const double settleStartMs = Brain.Timer.time(msec);
    while (Brain.Timer.time(msec) - settleStartMs < CLAW_SETTLE_TIME_MS) {
        if (isClawMoveCancelled()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    clawTightestPosDeg    = ClawMotor.position(degrees);
    clawGripStartMs       = Brain.Timer.time(msec);
    clawLastRecinchEndMs  = clawGripStartMs;
    clawActiveGripEnabled = true;
    clawInThermalCooldown = false;
    clawInPassiveHold     = false;
    clawRecinching        = false;
    return MoveResult::reachedTarget;
}

// Adaptive claw close: spins forward until jaws wrap around a cone (or hit empty limit),
// then engages firm cool-lock grip with 5.5W motor thermal protection.
MoveResult closeClawOnAnyObject() {
    resetClawGripState();

    if (!ClawMotor.installed()) {
        ClawMotor.stop(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    const double startTimeMs = Brain.Timer.time(msec);
    const double startPos    = ClawMotor.position(degrees);
    double lastPos           = startPos;
    double lastPosCheckMs    = startTimeMs + CLAW_SPINUP_GRACE_MS;

    ClawMotor.setMaxTorque(CLAW_CLOSE_TORQUE_PCT, percent);
    ClawMotor.spin(forward, CLAW_CLOSE_SPEED_PERCENT, percent);

    while (true) {
        if (isClawMoveCancelled()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }

        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = ClawMotor.position(degrees);
        const double traveled   = currentPos - startPos;

        // Reached max close travel limit (closed empty) — passive hold only so motor stays cool
        if ((traveled < 0.0 ? -traveled : traveled) >= CLAW_MAX_CLOSE_DEG) {
            ClawMotor.setMaxTorque(CLAW_EMPTY_HOLD_TORQUE_PCT, percent);
            ClawMotor.stop(TARGET_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        // Keep updating baseline during initial spin-up grace period
        if (nowMs - startTimeMs < CLAW_SPINUP_GRACE_MS) {
            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= CLAW_GRIP_DETECT_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < CLAW_GRIP_STALL_DEG) {
                // Jaws wrapped around cone! Apply firm cinch and low-heat active hold.
                return engageFirmClawGrip();
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= CLAW_CLOSE_TIMEOUT_MS) {
            return engageFirmClawGrip();
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Called every 20 ms during Driver Control while gripping a cone:
//  - Maintains gentle low-heat inward preload so cones can't wiggle
//  - Automatically re-cinches briefly if a bump pries the jaws back
//  - Drops to zero-heat passive hold after 0.25s or immediately if the 5.5W motor gets hot
void maintainClawGrip() {
    if (clawIsMoving || clawState.isAtFirst() || !clawActiveGripEnabled || !ClawMotor.installed()) {
        return;
    }

    const double nowMs  = Brain.Timer.time(msec);
    const double curPos = ClawMotor.position(degrees);
    const double tempC  = ClawMotor.temperature(temperatureUnits::celsius);

    // If the cone settles deeper into the jaws, lock in the new tighter baseline
    if (curPos > clawTightestPosDeg) {
        clawTightestPosDeg = curPos;
    }

    // Layer 1: Live temperature guard (protects 5.5W motor well below VEX's 55C throttle)
    if (!clawInThermalCooldown && tempC >= CLAW_TEMP_HOT_C) {
        clawInThermalCooldown = true;
        clawRecinching        = false;
        clawInPassiveHold     = true;
        ClawMotor.setMaxTorque(CLAW_HOT_HOLD_TORQUE_PCT, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        if (!autonActive) {
            showControllerLine(2, "Claw: COOL HOLD");
        }
        return;
    }
    if (clawInThermalCooldown) {
        if (tempC <= CLAW_TEMP_RESUME_C) {
            clawInThermalCooldown = false;
            // Stay in passive hold until a bump or new grab so we don't immediately re-heat
        } else {
            return;
        }
    }

    // Layer 2: On-demand bump re-cinch (tighter & stronger during 15s auton so cone never slips)
    const int    baseHoldTorque    = autonActive ? AUTON_CLAW_HOLD_TORQUE_PCT
                                                 : CLAW_PASSIVE_HOLD_TORQUE_PCT;
    const int    holdTorque        = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_HOLD_TORQUE_PCT
                                                                 : baseHoldTorque;
    const double slipThreshDeg     = autonActive ? AUTON_CLAW_RECINCH_SLIP_DEG
                                                 : CLAW_RECINCH_SLIP_DEG;
    const int    recinchCooldownMs = autonActive ? AUTON_CLAW_RECINCH_COOLDOWN_MS
                                                 : CLAW_RECINCH_COOLDOWN_MS;
    if (clawRecinching) {
        if (curPos >= clawTightestPosDeg - 0.5 || (nowMs - clawRecinchStartMs) >= CLAW_RECINCH_MAX_MS) {
            clawRecinching       = false;
            clawLastRecinchEndMs = nowMs;
            // Never relax clawTightestPosDeg looser after a bump; only tighten if deeper
            if (curPos > clawTightestPosDeg) {
                clawTightestPosDeg = curPos;
            }
            clawInPassiveHold    = true;
            ClawMotor.setMaxTorque(holdTorque, percent);
            ClawMotor.stop(TARGET_STOP_MODE);
        } else {
            const double recinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_RECINCH_VOLTS
                                                                : CLAW_RECINCH_VOLTS;
            ClawMotor.setMaxTorque(CLAW_RECINCH_TORQUE_PCT, percent);
            ClawMotor.spin(forward, recinchV, voltageUnits::volt);
        }
        return;
    }

    if (curPos < clawTightestPosDeg - slipThreshDeg &&
        (nowMs - clawLastRecinchEndMs) >= recinchCooldownMs) {
        clawRecinching     = true;
        clawRecinchStartMs = nowMs;
        const double recinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_RECINCH_VOLTS
                                                            : CLAW_RECINCH_VOLTS;
        ClawMotor.setMaxTorque(CLAW_RECINCH_TORQUE_PCT, percent);
        ClawMotor.spin(forward, recinchV, voltageUnits::volt);
        return;
    }

    // Layer 3: Lock into cool V5 position-hold right after brief 0.25s settle window
    if (!clawInPassiveHold && (nowMs - clawGripStartMs) >= CLAW_ACTIVE_HOLD_MAX_MS) {
        clawInPassiveHold = true;
        ClawMotor.setMaxTorque(holdTorque, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        return;
    }

    // Brief low-voltage transition preload before cool V5 hold engages
    if (!clawInPassiveHold) {
        const double holdV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                         : CLAW_HOLD_SQUEEZE_VOLTS;
        ClawMotor.setMaxTorque(holdTorque, percent);
        ClawMotor.spin(forward, holdV, voltageUnits::volt);
    }
}

// Adaptive claw open: spins reverse until back at open zero point (or physical open stop),
// then re-zeros the open position so every subsequent grip starts from a clean 0.0 deg.
// Pass forceFullOpen = true after a preloaded start so the first open always finds the physical open stop.
MoveResult openClawAdaptive(bool forceFullOpen) {
    resetClawGripState();

    if (!ClawMotor.installed()) {
        ClawMotor.stop(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    const double startTimeMs      = Brain.Timer.time(msec);
    const double startPos         = ClawMotor.position(degrees);
    const bool   hadForwardTravel = !forceFullOpen && (startPos > 15.0);
    double lastPos                = startPos;
    double lastPosCheckMs         = startTimeMs + CLAW_SPINUP_GRACE_MS;

    ClawMotor.setMaxTorque(CLAW_OPEN_TORQUE_PCT, percent);
    ClawMotor.spin(reverse, CLAW_OPEN_SPEED_PERCENT, percent);

    while (true) {
        if (isClawMoveCancelled()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = ClawMotor.position(degrees);

        // If closing moved forward (> 15 deg), stop once we return to 0.0 deg
        if (hadForwardTravel && currentPos <= CLAW_OPEN_TARGET_DEG + TARGET_TOLERANCE_DEG) {
            ClawMotor.stop(TARGET_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        // Also detect physical open hard stop after spin-up grace period
        if (nowMs - startTimeMs < CLAW_SPINUP_GRACE_MS) {
            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= CLAW_GRIP_DETECT_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < CLAW_GRIP_STALL_DEG) {
                // Reached physical open stop; re-zero motor encoder here
                ClawMotor.stop(TARGET_STOP_MODE);
                ClawMotor.setPosition(0.0, degrees);
                return MoveResult::reachedTarget;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            ClawMotor.stop(TARGET_STOP_MODE);
            if (forceFullOpen) {
                ClawMotor.setPosition(0.0, degrees);
            }
            return MoveResult::reachedTarget;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

void updateClawClosedDisplay() {
    if (clawInThermalCooldown) {
        showControllerLine(2, "Claw: COOL HOLD");
    } else {
        Controller1.Screen.setCursor(2, 1);
        Controller1.Screen.print("Claw: GRIP @ %3.0fd   ", getClawPositionDeg());
    }
}

// Smoothly ramps manual wrist rotation speed (+ = right/fwd, - = left/rev) to prevent jerks
void updateRotationSmoothOutput(double targetSignedPct, double dtSec) {
    const double curAbs         = (currentRotationCmdPct < 0.0) ? -currentRotationCmdPct : currentRotationCmdPct;
    const double tgtAbs         = (targetSignedPct       < 0.0) ? -targetSignedPct       : targetSignedPct;
    const bool   sameDir        = (currentRotationCmdPct * targetSignedPct >= 0.0);
    const bool   isAccelerating = sameDir && (tgtAbs > curAbs);

    const double rate = isAccelerating ? ROTATION_MANUAL_ACCEL_PCT_PER_SEC
                                       : ROTATION_MANUAL_DECEL_PCT_PER_SEC;
    currentRotationCmdPct = slewToward(currentRotationCmdPct, targetSignedPct, rate * dtSec);

    const double outAbs = (currentRotationCmdPct < 0.0) ? -currentRotationCmdPct : currentRotationCmdPct;
    if (outAbs < 1.0 && tgtAbs < 0.1) {
        currentRotationCmdPct = 0.0;
        RotationMotor.stop(brake);
    } else if (currentRotationCmdPct > 0.0) {
        RotationMotor.spin(forward, currentRotationCmdPct, percent);
    } else {
        RotationMotor.spin(reverse, -currentRotationCmdPct, percent);
    }
}

void toggleRotation() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving      = true;
    currentRotationCmdPct = 0.0;

    const bool movingToTurned = rotationState.isAtFirst();
    showControllerLine(3, movingToTurned ? "Rotate: TO 180" : "Rotate: TO HOME");

    const MoveResult result =
        moveUsingMotorEncoder(RotationMotor,
                              rotationState.nextTarget(),
                              ROTATION_KP,
                              ROTATION_MIN_SPEED_PERCENT,
                              ROTATION_MAX_SPEED_PERCENT,
                              brake,
                              false);

    if (result == MoveResult::reachedTarget) {
        rotationState.markMoveSucceeded();
        showControllerLine(3, rotationState.isAtFirst() ? "Rotate: HOME" : "Rotate: 180 DEG");
    } else if (result == MoveResult::cancelled) {
        // Field disabled mid-move; exit cleanly
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(3, "Rotate: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(3, "Rotate: TIMEOUT");
        Controller1.rumble("--");
    }

    currentRotationCmdPct = 0.0;
    rotationIsMoving      = false;
}

void rotateToHome() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving      = true;
    currentRotationCmdPct = 0.0;

    showControllerLine(3, "Rotate: TO HOME");

    const MoveResult result =
        moveUsingMotorEncoder(RotationMotor,
                              ROTATION_HOME_TARGET_DEG,
                              ROTATION_KP,
                              ROTATION_MIN_SPEED_PERCENT,
                              ROTATION_MAX_SPEED_PERCENT,
                              brake,
                              false);

    if (result == MoveResult::reachedTarget) {
        rotationState.resetToFirst();
        showControllerLine(3, "Rotate: HOME");
    } else if (result == MoveResult::cancelled) {
        // Field disabled mid-move; exit cleanly
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(3, "Rotate: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(3, "Rotate: TIMEOUT");
        Controller1.rumble("--");
    }

    currentRotationCmdPct = 0.0;
    rotationIsMoving      = false;
}
