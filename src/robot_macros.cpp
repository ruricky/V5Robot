#include "robot_macros.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "drivetrain.h"
#include "claw.h"
#include "dr4b.h"

using namespace vex;

volatile bool        autonActive            = false;
volatile bool        clawNeedsFullOpen      = CLAW_STARTS_PRELOADED;
volatile bool        macroIsRunning         = false;
volatile bool        driveIsMacroActive     = false;
volatile bool        clawClosingInProgress  = false;
volatile bool        xxUpgradeRequested     = false;
volatile MacroAction pendingMacroAction     = MacroAction::none;
double               lastClawXPressMs       = 0.0;
double               lastClawCloseStartMs   = 0.0;

// Universal abort check for ALL driver macros: L1 or R1 (or field disable) instantly aborts
bool isMacroAbortRequested() {
    if (autonActive) {
        return !canRunAutonomous();
    }
    return !canRunDriverControl() ||
           DR4B_UP_BUTTON.pressing() ||
           DR4B_DOWN_BUTTON.pressing();
}

// Mode-aware cancellation check for claw open/close/cinch loops (works in both Auton & Driver)
bool isClawMoveCancelled() {
    if (autonActive) {
        return !canRunAutonomous();
    }
    return !Competition.isEnabled() || (macroIsRunning && isMacroAbortRequested());
}

void resetMacroState() {
    macroIsRunning        = false;
    driveIsMacroActive    = false;
    clawClosingInProgress = false;
    xxUpgradeRequested    = false;
    pendingMacroAction    = MacroAction::none;
    lastClawXPressMs      = 0.0;
    lastClawCloseStartMs  = 0.0;
}

void DriveMoveController::init(double distanceInches,
                               double speed,
                               double accelPps,
                               int    timeout,
                               bool   contactHold,
                               int    holdMs) {
    dirSign           = (distanceInches >= 0.0) ? 1.0 : -1.0;
    const double absI = (distanceInches < 0.0) ? -distanceInches : distanceInches;
    targetDeg         = driveInchesToMotorDeg(absI);
    speedPct          = speed;
    accelPctPerSec    = accelPps;
    timeoutMs         = timeout;
    enableContactHold = contactHold;
    contactHoldMs     = holdMs;

    startLeftDeg      = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    startRightDeg     = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    startTimeMs       = Brain.Timer.time(msec);
    phaseStartMs      = startTimeMs;
    cmdMag            = 0.0;
    lastStallAvgDeg   = 0.0;
    lastStallCheckMs  = startTimeMs;
    phase             = Phase::driving;
    timedOut          = false;
    result            = MoveResult::reachedTarget;

    driveIsMacroActive   = true;
    currentLeftDrivePct  = 0.0;
    currentRightDrivePct = 0.0;
}

void DriveMoveController::cancel() {
    restoreDriveCoastMode();
    driveIsMacroActive = false;
    phase              = Phase::done;
    result             = MoveResult::cancelled;
}

bool DriveMoveController::step(double dtSec) {
    if (phase == Phase::done) return true;

    if (isMacroAbortRequested()) {
        cancel();
        return true;
    }

    const double nowMs = Brain.Timer.time(msec);

    if (phase == Phase::driving) {
        const double leftTraveled  = (getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg) * dirSign;
        const double rightTraveled = (getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg) * dirSign;
        const double avgTraveled   = (leftTraveled + rightTraveled) / 2.0;
        const double remainingDeg  = targetDeg - avgTraveled;

        if (remainingDeg <= 3.0) {
            stopAllDriveMotors(vex::brake);
            phaseStartMs = nowMs;
            phase        = Phase::braking;
            return false;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            timedOut = true;
            stopAllDriveMotors(vex::brake);
            phaseStartMs = nowMs;
            phase        = Phase::braking;
            return false;
        }

        // Stall detection: bar contact for push macros, obstacle guard for reverse backup
        const int    stallGraceMs  = enableContactHold ? MACRO_PUSH_STALL_GRACE_MS  : 250;
        const int    stallWindowMs = enableContactHold ? MACRO_PUSH_STALL_WINDOW_MS : 220;
        const double stallDeg      = enableContactHold ? MACRO_PUSH_STALL_DEG       : 2.0;

        if (nowMs - startTimeMs < stallGraceMs) {
            lastStallAvgDeg  = avgTraveled;
            lastStallCheckMs = nowMs;
        } else if (nowMs - lastStallCheckMs >= stallWindowMs) {
            const double moved    = avgTraveled - lastStallAvgDeg;
            const double movedAbs = (moved < 0.0) ? -moved : moved;
            if (movedAbs < stallDeg) {
                if (enableContactHold && contactHoldMs > 0) {
                    const double pushOut = dirSign * speedPct;
                    driveSide(leftAxle2,  leftAxle3,  pushOut);
                    driveSide(rightAxle2, rightAxle3, pushOut);
                    phaseStartMs = nowMs;
                    phase        = Phase::contactHold;
                    return false;
                }
                timedOut = !enableContactHold;
                stopAllDriveMotors(vex::brake);
                phaseStartMs = nowMs;
                phase        = Phase::braking;
                return false;
            }
            lastStallAvgDeg  = avgTraveled;
            lastStallCheckMs = nowMs;
        }

        double desiredMag = speedPct;
        if (!enableContactHold && remainingDeg < 30.0) {
            desiredMag = clampPercent(remainingDeg * 1.2, 18.0, speedPct);
        }

        if (cmdMag < 14.0 && desiredMag > 14.0) {
            cmdMag = 14.0;
        }
        cmdMag = slewToward(cmdMag, desiredMag, accelPctPerSec * dtSec);

        const double headingErr = leftTraveled - rightTraveled;
        const double trim       = clampPercent(headingErr * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
        const double leftOut    = dirSign * clampPercent(cmdMag - trim, 0.0, 100.0);
        const double rightOut   = dirSign * clampPercent(cmdMag + trim, 0.0, 100.0);

        driveSide(leftAxle2,  leftAxle3,  leftOut);
        driveSide(rightAxle2, rightAxle3, rightOut);
        return false;
    }

    if (phase == Phase::contactHold) {
        if (nowMs - phaseStartMs >= contactHoldMs) {
            stopAllDriveMotors(vex::brake);
            phaseStartMs = nowMs;
            phase        = Phase::braking;
        }
        return false;
    }

    if (phase == Phase::braking) {
        if (nowMs - phaseStartMs >= 40.0) {
            restoreDriveCoastMode();
            driveIsMacroActive = false;
            phase              = Phase::done;
            result             = timedOut ? MoveResult::timedOut : MoveResult::reachedTarget;
            return true;
        }
        return false;
    }

    return true;
}

// Blocking encoder drive wrapper (used by Macro A)
MoveResult driveMacroDistance(double distanceInches,
                              double speedPct,
                              double accelPctPerSec,
                              int    timeoutMs,
                              bool   enableContactHold,
                              int    contactHoldMs) {
    if (isMacroAbortRequested()) {
        return MoveResult::cancelled;
    }

    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;
    DriveMoveController ctrl;
    ctrl.init(distanceInches, speedPct, accelPctPerSec, timeoutMs, enableContactHold, contactHoldMs);

    while (!ctrl.step(dtSec)) {
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return ctrl.result;
}

// Step 2 of Macro 1 (XX): Instantly lift DR4B AND back up simultaneously!
void runXXPostCloseSequence() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    dr4bIsMoving = true;
    const double liftTargetDeg =
        clampPercent(getDr4bPositionDeg() + MACRO_XX_LIFT_DELTA_DEG, 0.0, DR4B_MAX_LIMIT_DEG);
    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;

    Dr4bMoveController liftCtrl;
    liftCtrl.init(liftTargetDeg,
                  MACRO_XX_LIFT_SPEED_PCT,
                  DR4B_PREC_MAX_DOWN_PCT,
                  MACRO_XX_LIFT_TOLERANCE_DEG,
                  0,
                  MACRO_XX_LIFT_TIMEOUT_MS,
                  true); // One-way upward hop: latch hold immediately once target is reached

    DriveMoveController driveCtrl;
    driveCtrl.init(-MACRO_XX_BACKUP_INCHES,
                   MACRO_XX_BACKUP_SPEED_PCT,
                   MACRO_XX_BACKUP_ACCEL_PPS,
                   MACRO_XX_BACKUP_TIMEOUT_MS,
                   false,
                   0);

    // Run both lift and straight reverse simultaneously in lockstep!
    while (!liftCtrl.done || driveCtrl.phase != DriveMoveController::Phase::done) {
        if (isMacroAbortRequested()) {
            driveCtrl.cancel();
            if (!canRunDriverControl()) {
                currentDr4bCmdPct = 0.0;
                stopDr4b(FAULT_STOP_MODE);
            }
            dr4bIsMoving = false;
            if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
            return;
        }

        if (!liftCtrl.done) {
            liftCtrl.step(dtSec);
            if (liftCtrl.done && liftCtrl.result == MoveResult::deviceDisconnected) {
                driveCtrl.cancel();
                break;
            }
        }

        if (driveCtrl.phase != DriveMoveController::Phase::done) {
            driveCtrl.step(dtSec);
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    if (!dr4bIsHolding && liftCtrl.result != MoveResult::deviceDisconnected) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
    }
    dr4bIsMoving = false;

    if (liftCtrl.result == MoveResult::cancelled || driveCtrl.result == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (liftCtrl.result == MoveResult::deviceDisconnected) {
        showControllerLine(1, "DR4B: DEVICE ERR");
        Controller1.rumble("---");
    } else if (liftCtrl.result == MoveResult::reachedTarget &&
               driveCtrl.result == MoveResult::reachedTarget) {
        showControllerLine(1, "MACRO XX: DONE");
    } else if (canRunDriverControl()) {
        showControllerLine(1, "MACRO XX: TMOUT");
    }
}

// Handles normal single-click X claw toggle AND zero-delay double-click X macro upgrade
void runClawToggleOrXX() {
    if (!canRunDriverControl() || clawIsMoving) {
        clawClosingInProgress = false;
        xxUpgradeRequested    = false;
        macroIsRunning        = false;
        return;
    }

    clawIsMoving = true;
    const bool movingToClosed = clawState.isAtFirst();
    clawClosingInProgress     = movingToClosed;

    MoveResult result;
    if (movingToClosed) {
        result = closeClawOnAnyObject();
    } else {
        result = openClawAdaptive(clawNeedsFullOpen);
    }

    clawClosingInProgress = false;

    if (result == MoveResult::reachedTarget) {
        if (!movingToClosed) {
            clawNeedsFullOpen = false;
        }
        clawState.markMoveSucceeded();
    }

    // Release clawIsMoving BEFORE running lift/backup so maintainClawGrip() holds the cone!
    clawIsMoving = false;

    const bool runFollowUp = movingToClosed &&
                             (result == MoveResult::reachedTarget) &&
                             xxUpgradeRequested;
    xxUpgradeRequested = false;

    if (runFollowUp) {
        // Launch simultaneous lift + back-up IMMEDIATELY with zero screen-radio delay!
        macroIsRunning = true;
        runXXPostCloseSequence();
        updateClawClosedDisplay();
    } else if (result == MoveResult::reachedTarget) {
        if (clawState.isAtFirst()) {
            showControllerLine(2, "Claw: OPEN (0d)");
        } else {
            updateClawClosedDisplay();
        }
    } else if (result == MoveResult::cancelled) {
        if (macroIsRunning && canRunDriverControl()) {
            showControllerLine(1, "MACRO: ABORTED");
            showControllerLine(2, clawState.isAtFirst() ? "Claw: OPEN (0d)" : "Claw: GRIPPED");
        }
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(2, "Claw: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(2, "Claw: TIMEOUT");
        Controller1.rumble("--");
    }

    macroIsRunning = false;
}

// Macro 2 (Button A): Ensure claw closed completely -> exact DR4B height -> forward bar push
void runBarPushMacro() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    bool closedClawNow = false;

    // Step 1: Ensure the claw is closed & cinched firmly before lifting
    // (also cinches a hand-placed preloaded cone if Driver Control started without auton)
    if (clawState.isAtFirst() || (clawNeedsFullOpen && !clawActiveGripEnabled)) {
        clawIsMoving = true;
        const MoveResult clawRes = closeClawOnAnyObject();
        clawIsMoving = false;

        if (clawRes != MoveResult::reachedTarget) {
            if (clawRes == MoveResult::cancelled) {
                if (canRunDriverControl()) {
                    showControllerLine(1, "MACRO: ABORTED");
                    showControllerLine(2, clawState.isAtFirst() ? "Claw: OPEN (0d)" : "Claw: PRELOAD");
                }
            } else if (clawRes == MoveResult::deviceDisconnected) {
                showControllerLine(2, "Claw: DEVICE ERR");
                Controller1.rumble("---");
            } else if (canRunDriverControl()) {
                showControllerLine(2, "Claw: TIMEOUT");
                Controller1.rumble("--");
            }
            return;
        }

        clawState.setAtFirst(false);
        closedClawNow = true;
    }

    if (isMacroAbortRequested()) {
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 2: Lift/move DR4B crisply to exact target height (no screen-radio lag before starting)
    dr4bIsMoving = true;
    const MoveResult liftRes = moveDr4bPrecision(MACRO_PUSH_TARGET_HEIGHT_DEG,
                                                 DR4B_PREC_MAX_UP_PCT,
                                                 DR4B_PREC_MAX_DOWN_PCT,
                                                 DR4B_PREC_TOLERANCE_DEG,
                                                 DR4B_PREC_SETTLE_MS,
                                                 DR4B_PREC_TIMEOUT_MS);
    if (liftRes != MoveResult::reachedTarget) {
        dr4bIsMoving = false;
        if (closedClawNow) updateClawClosedDisplay();
        if (liftRes == MoveResult::cancelled) {
            if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        } else if (liftRes == MoveResult::deviceDisconnected) {
            showControllerLine(1, "DR4B: DEVICE ERR");
            Controller1.rumble("---");
        } else if (canRunDriverControl()) {
            showControllerLine(1, "MACRO A: H ERR");
            Controller1.rumble("--");
        }
        return;
    }

    if (isMacroAbortRequested()) {
        dr4bIsMoving = false;
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 3: Immediately drive forward smoothly to push against the bar
    // (DR4B stays rigidly locked in hold at target height during push)
    const MoveResult pushRes = driveMacroDistance(MACRO_PUSH_DRIVE_INCHES,
                                                  MACRO_PUSH_DRIVE_SPEED_PCT,
                                                  MACRO_PUSH_ACCEL_PPS,
                                                  MACRO_PUSH_TIMEOUT_MS,
                                                  true,
                                                  MACRO_PUSH_CONTACT_HOLD_MS);
    dr4bIsMoving = false;

    if (closedClawNow) {
        updateClawClosedDisplay();
    }

    if (pushRes == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (pushRes == MoveResult::reachedTarget) {
        Controller1.Screen.setCursor(1, 1);
        Controller1.Screen.print("A DONE @ %5.1fd    ", getDr4bPositionDeg());
    } else if (canRunDriverControl()) {
        showControllerLine(1, "MACRO A: TMOUT");
    }
}

// Non-blocking Button X handler: zero-delay single-click toggle + double-click XX upgrade
void onClawXPressed() {
    if (!canRunDriverControl() || macroIsRunning) return;

    const double nowMs = Brain.Timer.time(msec);

    // Case 1: 2nd X tap while closing (or queued to close) -> zero-delay upgrade to XX macro
    const bool closingOrQueuedToClose =
        clawClosingInProgress ||
        (pendingMacroAction == MacroAction::clawToggle && clawState.isAtFirst());
    if (closingOrQueuedToClose &&
        !dr4bIsMoving &&
        lastClawXPressMs > 0.0 &&
        (nowMs - lastClawXPressMs) <= MACRO_XX_DOUBLE_CLICK_MS) {
        if (!isMacroAbortRequested()) {
            xxUpgradeRequested   = true;
            macroIsRunning       = true;
            lastClawXPressMs     = 0.0;
            lastClawCloseStartMs = 0.0;
        }
        return;
    }

    // Case 2: Claw already finished closing quickly and 2nd X tap arrives inside window
    if (!clawIsMoving &&
        !dr4bIsMoving &&
        pendingMacroAction == MacroAction::none &&
        !clawState.isAtFirst() &&
        lastClawCloseStartMs > 0.0 &&
        (nowMs - lastClawCloseStartMs) <= MACRO_XX_DOUBLE_CLICK_MS) {
        if (!isMacroAbortRequested()) {
            macroIsRunning       = true;
            lastClawCloseStartMs = 0.0;
            lastClawXPressMs     = 0.0;
            pendingMacroAction   = MacroAction::xxLiftAndBackOnly;
        }
        return;
    }

    // Case 3: Normal single-click X (zero latency)
    if (clawIsMoving || pendingMacroAction != MacroAction::none) {
        return;
    }

    lastClawXPressMs = nowMs;
    if (clawState.isAtFirst()) {
        lastClawCloseStartMs  = nowMs;
        clawClosingInProgress = true; // Closes race window before worker task picks up action
    } else {
        lastClawCloseStartMs = 0.0;
    }
    pendingMacroAction = MacroAction::clawToggle;
}

// Non-blocking Button A handler: queues Macro 2 (Precision Bar-Push)
void onPushMacroAPressed() {
    if (!canRunDriverControl() || isMacroAbortRequested()) return;
    if (macroIsRunning || clawIsMoving || dr4bIsMoving || pendingMacroAction != MacroAction::none) {
        return;
    }
    macroIsRunning     = true;
    pendingMacroAction = MacroAction::barPush;
}

// Single persistent VEXos worker task: executes claw toggles and macros sequentially
// with zero callback blocking and zero risk of overlapping tasks.
int macroWorkerTask() {
    while (true) {
        if (!canRunDriverControl()) {
            pendingMacroAction = MacroAction::none;
            wait(20, msec);
            continue;
        }

        const MacroAction action = pendingMacroAction;
        if (action == MacroAction::none) {
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }

        pendingMacroAction = MacroAction::none;

        if (action == MacroAction::clawToggle) {
            runClawToggleOrXX();
        } else if (action == MacroAction::xxLiftAndBackOnly) {
            macroIsRunning = true;
            runXXPostCloseSequence();
            macroIsRunning = false;
        } else if (action == MacroAction::barPush) {
            macroIsRunning = true;
            runBarPushMacro();
            macroIsRunning = false;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return 0;
}
