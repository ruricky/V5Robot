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
// static bool       clawPreloadCinched     = false; // Commented out (only used by Macro A)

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
    // clawPreloadCinched = false; // Commented out (only used by Macro A)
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

        // Stall detection: obstacle guard for reverse backup (Macro A contactHold constants commented out)
        // const int    stallGraceMs  = enableContactHold ? MACRO_PUSH_STALL_GRACE_MS  : 250;
        // const int    stallWindowMs = enableContactHold ? MACRO_PUSH_STALL_WINDOW_MS : 220;
        // const double stallDeg      = enableContactHold ? MACRO_PUSH_STALL_DEG       : 2.0;
        const int    stallGraceMs  = 250;
        const int    stallWindowMs = 220;
        const double stallDeg      = 2.0;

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

/* Commented out (only used by Macro A)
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
*/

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

/* ---- Macro 2 (Button A) COMMENTED OUT — Button A double-tap now reverses drivetrain ----
// Macro 2 (Button A): Strike -> Moderate Backup -> Full Reset to Original Pos (Ready for next A press)
void runBarPushMacro() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    bool closedClawNow = false;

    // Step 1: Ensure the claw is closed firmly before lifting (skipped on repeat strikes if already closed)
    if (clawState.isAtFirst() ||
        (clawNeedsFullOpen && !clawPreloadCinched && !clawActiveGripEnabled)) {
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
        clawPreloadCinched = true;
        closedClawNow      = true;
    }

    if (isMacroAbortRequested()) {
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 2a: If physical bottom stop hasn't been confirmed yet, do a quick bottom tap
    // so 0.0 deg is guaranteed to be the real physical bottom stop before lifting to 210 deg.
    dr4bIsMoving = true;
    if (!dr4bBottomConfirmed) {
        const MoveResult homeRes = lowerDr4bToBottomAndZero(true);
        if (homeRes != MoveResult::reachedTarget) {
            dr4bIsMoving = false;
            if (closedClawNow) updateClawClosedDisplay();
            if (homeRes == MoveResult::cancelled) {
                if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
            } else if (homeRes == MoveResult::deviceDisconnected) {
                showControllerLine(1, "DR4B: DEVICE ERR");
                Controller1.rumble("---");
            } else if (canRunDriverControl()) {
                showControllerLine(1, "MACRO A: 0 ERR");
                Controller1.rumble("--");
            }
            return;
        }
    }

    // Step 2b: Lift DR4B smoothly & accurately to strike height (~210 deg from true 0 bottom)
    const MoveResult liftRes = moveDr4bPrecision(MACRO_PUSH_TARGET_HEIGHT_DEG,
                                                 MACRO_PUSH_LIFT_UP_PCT,
                                                 MACRO_PUSH_LIFT_DOWN_PCT,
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

    // Step 3: Drive forward smoothly to strike/push against the bar while recording actual travel
    // (DR4B stays rigidly locked in hold at ~210 deg during strike)
    const double pushStartL = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double pushStartR = getDriveSidePositionDeg(rightAxle2, rightAxle3);

    const MoveResult pushRes = driveMacroDistance(MACRO_PUSH_DRIVE_INCHES,
                                                  MACRO_PUSH_DRIVE_SPEED_PCT,
                                                  MACRO_PUSH_ACCEL_PPS,
                                                  MACRO_PUSH_TIMEOUT_MS,
                                                  true,
                                                  MACRO_PUSH_CONTACT_HOLD_MS);

    if (pushRes == MoveResult::cancelled || isMacroAbortRequested()) {
        dr4bIsMoving = false;
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    const double pushMovedDeg =
        ((getDriveSidePositionDeg(leftAxle2, leftAxle3) - pushStartL) +
         (getDriveSidePositionDeg(rightAxle2, rightAxle3) - pushStartR)) / 2.0;
    const double actualPushIn = (pushMovedDeg > 0.0) ? driveMotorDegToInches(pushMovedDeg) : 0.0;

    // Step 4: Back up smoothly at moderate speed (not too fast, not slow) back to original spot
    // (DR4B remains held up while clearing the bar so claw never snags)
    double backupIn = actualPushIn + MACRO_PUSH_BACKUP_EXTRA_INCHES;
    if (backupIn < MACRO_PUSH_BACKUP_MIN_INCHES) {
        backupIn = MACRO_PUSH_BACKUP_MIN_INCHES;
    }

    const MoveResult backRes = driveMacroDistance(-backupIn,
                                                  MACRO_PUSH_BACKUP_SPEED_PCT,
                                                  MACRO_PUSH_BACKUP_ACCEL_PPS,
                                                  MACRO_PUSH_BACKUP_TIMEOUT_MS,
                                                  false,
                                                  0);

    if (backRes == MoveResult::cancelled || isMacroAbortRequested()) {
        dr4bIsMoving = false;
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 5a: Reset DR4B smoothly all the way back down to physical bottom stop and re-zero to 0.0 deg
    const MoveResult resetLiftRes = lowerDr4bToBottomAndZero(true);
    dr4bIsMoving = false;

    if (resetLiftRes == MoveResult::cancelled || isMacroAbortRequested()) {
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }
    if (resetLiftRes == MoveResult::deviceDisconnected) {
        if (closedClawNow) updateClawClosedDisplay();
        showControllerLine(1, "DR4B: DEVICE ERR");
        Controller1.rumble("---");
        return;
    }

    // Step 5b: If wrist was rotated off home, smoothly return wrist to 0.0 deg (abortable via L1/R1)
    if (RotationMotor.installed() && !rotationIsMoving) {
        const double wristErr = ROTATION_HOME_TARGET_DEG - RotationMotor.position(degrees);
        const double wristAbs = (wristErr < 0.0) ? -wristErr : wristErr;
        if (wristAbs > TARGET_TOLERANCE_DEG) {
            rotationIsMoving      = true;
            currentRotationCmdPct = 0.0;
            const double startMs  = Brain.Timer.time(msec);
            while (!isMacroAbortRequested() && RotationMotor.installed()) {
                const double err  = ROTATION_HOME_TARGET_DEG - RotationMotor.position(degrees);
                const double absE = (err < 0.0) ? -err : err;
                if (absE <= TARGET_TOLERANCE_DEG) {
                    RotationMotor.stop(brake);
                    rotationState.resetToFirst();
                    break;
                }
                if (Brain.Timer.time(msec) - startMs >= MOVEMENT_TIMEOUT_MS) {
                    RotationMotor.stop(brake);
                    break;
                }
                const double spd = clampedControlPercent(err,
                                                         ROTATION_KP,
                                                         ROTATION_MIN_SPEED_PERCENT,
                                                         ROTATION_MAX_SPEED_PERCENT);
                RotationMotor.spin(err > 0.0 ? forward : reverse, spd, percent);
                wait(CONTROL_LOOP_DELAY_MS, msec);
            }
            RotationMotor.stop(brake);
            currentRotationCmdPct = 0.0;
            rotationIsMoving      = false;
        }
    }

    if (isMacroAbortRequested()) {
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    if (closedClawNow) {
        updateClawClosedDisplay();
    }

    // Done & reset to original position — waits idle until driver presses Button A again!
    if (resetLiftRes == MoveResult::reachedTarget &&
        pushRes == MoveResult::reachedTarget &&
        backRes == MoveResult::reachedTarget) {
        showControllerLine(1, "A READY (0.0d)");
    } else if (canRunDriverControl()) {
        showControllerLine(1, "A RESET DONE");
    }
}
*/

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

/* Commented out (Macro A disabled — Button A double-tap now reverses drivetrain)
// Non-blocking Button A handler: queues Macro 2 (Precision Bar-Push)
void onPushMacroAPressed() {
    if (!canRunDriverControl() || isMacroAbortRequested()) return;
    if (macroIsRunning || clawIsMoving || dr4bIsMoving || pendingMacroAction != MacroAction::none) {
        return;
    }
    macroIsRunning     = true;
    pendingMacroAction = MacroAction::barPush;
}
*/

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
        }
        /* Commented out (Macro A disabled)
        else if (action == MacroAction::barPush) {
            macroIsRunning = true;
            runBarPushMacro();
            macroIsRunning = false;
        }
        */

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return 0;
}
