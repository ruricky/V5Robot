#include "autonomous.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "drivetrain.h"
#include "claw.h"
#include "dr4b.h"
#include "robot_macros.h"

using namespace vex;

bool   imuCalibrated          = false;
double autonTrackedHeadingDeg = 0.0;

bool imuAvailable() {
    return InertialSensor.installed() && imuCalibrated && !InertialSensor.isCalibrating();
}

double getImuRotationDeg() {
    return InertialSensor.rotation(degrees) * IMU_ROTATION_SIGN;
}

double driveCmToMotorDeg(double cm) {
    return driveInchesToMotorDeg((cm / CM_PER_INCH) * AUTON_DRIVE_DISTANCE_SCALE);
}

// Wait while keeping claw cool-lock grip maintenance active and respecting 15s auton end
void autonWait(int ms) {
    const double startMs = Brain.Timer.time(msec);
    while (canRunAutonomous() && (Brain.Timer.time(msec) - startMs) < ms) {
        maintainClawGrip();
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Initializes robot state at t = 0 of the 15-second autonomous period.
// startsPreloaded = true when a cone starts already inside/between the claw jaws.
void autonBegin(bool startsPreloaded, double startDr4bDeg) {
    autonActive            = true;
    clawNeedsFullOpen      = startsPreloaded;
    clawIsMoving           = false;
    rotationIsMoving       = false;
    dr4bIsMoving           = false;
    dr4bIsHolding          = false;
    currentLeftDrivePct    = 0.0;
    currentRightDrivePct   = 0.0;
    currentRotationCmdPct  = 0.0;
    currentDr4bCmdPct      = 0.0;
    resetClawGripState();
    resetMacroState();

    // Trust starting DR4B position so Driver Control will NOT re-home or wipe height after auton
    setDr4bPositionDeg(startDr4bDeg);
    dr4bHomed                = true;
    dr4bInitializedInSession = true;
    dr4bBottomConfirmed      = (startDr4bDeg <= 1.0);
    stopDr4b(DR4B_STOP_MODE);

    // Use brake mode on drivetrain during autonomous for crisp stops
    leftAxle2.setStopping(vex::brake);
    leftAxle3.setStopping(vex::brake);
    rightAxle2.setStopping(vex::brake);
    rightAxle3.setStopping(vex::brake);
    stopAllDriveMotors(vex::brake);

    // Wait for Port 5 IMU calibration to finish if still calibrating so gyro bias never corrupts
    if (InertialSensor.installed()) {
        const double waitStartMs = Brain.Timer.time(msec);
        while (InertialSensor.isCalibrating() &&
               canRunAutonomous() &&
               (Brain.Timer.time(msec) - waitStartMs) < IMU_CALIBRATE_TIMEOUT_MS) {
            wait(20, msec);
        }
        wait(20, msec);
        InertialSensor.setRotation(0.0, degrees);
        InertialSensor.setHeading(0.0, degrees);
        imuCalibrated = !InertialSensor.isCalibrating();
    }
    autonTrackedHeadingDeg = 0.0;
}

// Close claw firmly onto a cone (reuses adaptive contact detection + cool-lock grip)
MoveResult autonClawClose() {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    clawIsMoving = true;
    const MoveResult res = closeClawOnAnyObject();
    if (res == MoveResult::reachedTarget) {
        clawState.setAtFirst(false); // Marked CLOSED / GRIPPED
    }
    clawIsMoving = false;
    return res;
}

// Open claw to drop cone (first open after a preloaded start finds & zeros the physical open stop)
MoveResult autonClawOpen() {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    clawIsMoving = true;
    const MoveResult res = openClawAdaptive(clawNeedsFullOpen);
    if (res == MoveResult::reachedTarget) {
        clawNeedsFullOpen = false;
        clawState.setAtFirst(true); // Marked OPEN
    }
    clawIsMoving = false;
    return res;
}

// Move DR4B to an exact motor-degree height (0 = bottom, 650 = max)
MoveResult autonLiftTo(double targetDeg,
                       double maxUpPct,
                       double maxDownPct,
                       int    timeoutMs) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double clampedTarget = clampPercent(targetDeg, 0.0, DR4B_MAX_LIMIT_DEG);
    const double curPos        = getDr4bPositionDeg();
    if ((clampedTarget - curPos < 0.0 ? curPos - clampedTarget : clampedTarget - curPos) <= DR4B_PREC_TOLERANCE_DEG) {
        stopDr4b(DR4B_STOP_MODE);
        return MoveResult::reachedTarget;
    }

    const double safeUpPct   = (maxUpPct   < DR4B_PREC_MIN_UP_PCT)   ? DR4B_PREC_MIN_UP_PCT   : maxUpPct;
    const double safeDownPct = (maxDownPct < DR4B_PREC_MIN_DOWN_PCT) ? DR4B_PREC_MIN_DOWN_PCT : maxDownPct;

    dr4bIsMoving = true;
    const MoveResult res = moveDr4bPrecision(clampedTarget,
                                             safeUpPct,
                                             safeDownPct,
                                             DR4B_PREC_TOLERANCE_DEG,
                                             DR4B_PREC_SETTLE_MS,
                                             timeoutMs,
                                             true);
    dr4bIsMoving = false;
    return res;
}

// Move DR4B up (+deltaDeg) or down (-deltaDeg) relative to current height
MoveResult autonLiftBy(double deltaDeg,
                       double maxUpPct,
                       double maxDownPct,
                       int    timeoutMs) {
    return autonLiftTo(getDr4bPositionDeg() + deltaDeg, maxUpPct, maxDownPct, timeoutMs);
}

// Rotate wrist to target degrees (0 = home, 180 = flipped)
MoveResult autonWristTo(double targetDeg) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    rotationIsMoving = true;
    const double scaledMax = clampPercent(ROTATION_MAX_SPEED_PERCENT * AUTON_SPEED_SCALE,
                                          ROTATION_MIN_SPEED_PERCENT,
                                          ROTATION_MAX_SPEED_PERCENT);
    const MoveResult res = moveUsingMotorEncoder(RotationMotor,
                                                 targetDeg,
                                                 ROTATION_KP,
                                                 ROTATION_MIN_SPEED_PERCENT,
                                                 scaledMax,
                                                 brake,
                                                 false);
    if (res == MoveResult::reachedTarget) {
        const double distHome = (targetDeg - ROTATION_HOME_TARGET_DEG < 0.0)
                                    ? -(targetDeg - ROTATION_HOME_TARGET_DEG)
                                    :  (targetDeg - ROTATION_HOME_TARGET_DEG);
        const double distTurn = (targetDeg - ROTATION_TURNED_TARGET_DEG < 0.0)
                                    ? -(targetDeg - ROTATION_TURNED_TARGET_DEG)
                                    :  (targetDeg - ROTATION_TURNED_TARGET_DEG);
        rotationState.setAtFirst(distHome <= distTurn);
    }
    rotationIsMoving = false;
    return res;
}

// Straight precision drive in CENTIMETERS (+ = forward, - = backward).
// Automatically holds IMU heading (with encoder-sync fallback) and applies anti-tip scaling
// whenever the DR4B is raised.
MoveResult autonDriveCm(double distanceCm,
                        double maxSpeedPct,
                        int    timeoutMs) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double absCm = (distanceCm < 0.0) ? -distanceCm : distanceCm;
    if (absCm < 0.2) {
        stopAllDriveMotors(vex::brake);
        return MoveResult::reachedTarget;
    }

    const double targetSignedDeg = driveCmToMotorDeg(distanceCm);
    const double startLeftDeg    = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double startRightDeg   = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    const double holdHeadingDeg  = autonTrackedHeadingDeg;
    const double dtSec           = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs     = Brain.Timer.time(msec);

    double prevAvgSigned     = 0.0;
    double filteredVelDegSec = 0.0;
    double cmdMag            = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;
    double lastStallPos      = 0.0;
    double lastStallCheckMs  = startTimeMs;

    while (true) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::cancelled;
        }

        maintainClawGrip();

        const double nowMs         = Brain.Timer.time(msec);
        const double leftSigned    = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg;
        const double rightSigned   = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned     = (leftSigned + rightSigned) / 2.0;
        const double errorDeg      = targetSignedDeg - avgSigned;
        const double absErrorDeg   = (errorDeg < 0.0) ? -errorDeg : errorDeg;

        const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
        filteredVelDegSec   = 0.65 * filteredVelDegSec + 0.35 * rawVel;
        prevAvgSigned       = avgSigned;

        // Arrived inside tolerance band -> brake and confirm settle
        if (absErrorDeg <= AUTON_DRIVE_TOLERANCE_DEG) {
            stopAllDriveMotors(vex::brake);
            cmdMag = 0.0;
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= AUTON_DRIVE_SETTLE_MS) {
                return MoveResult::reachedTarget;
            }
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }
        settledMs = 0;

        // Obstacle / wall stall protection so a bump never burns the whole 15s clock
        if (nowMs - startTimeMs < AUTON_DRIVE_STALL_GRACE_MS) {
            lastStallPos     = avgSigned;
            lastStallCheckMs = nowMs;
        } else if (nowMs - lastStallCheckMs >= AUTON_DRIVE_STALL_WINDOW_MS) {
            const double moved    = avgSigned - lastStallPos;
            const double movedAbs = (moved < 0.0) ? -moved : moved;
            if (movedAbs < AUTON_DRIVE_STALL_DEG) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::timedOut;
            }
            lastStallPos     = avgSigned;
            lastStallCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::timedOut;
        }

        // Height-aware anti-tip cap + smooth takeoff slew
        const double liftDeg       = getDr4bPositionDeg();
        const double antiTipCap    = maxSpeedPct * getAntiTipDriveMultiplier(liftDeg);
        const double effectiveMax  = (antiTipCap < AUTON_DRIVE_MIN_SPEED_PCT)
                                         ? AUTON_DRIVE_MIN_SPEED_PCT
                                         : antiTipCap;
        const double slewRatePps   = getAntiTipDriveSlewRate(liftDeg);

        const double errSignDbl    = (errorDeg >= 0.0) ? 1.0 : -1.0;
        const int    errSign       = (errorDeg >= 0.0) ? 1 : -1;
        if (prevErrSign != 0 && errSign != prevErrSign) {
            cmdMag = 0.0;
        }
        prevErrSign = errSign;

        // Direction ALWAYS follows errorDeg; D-term only brakes smoothly and NEVER flips direction
        const double velTowardTarget = filteredVelDegSec * errSignDbl;
        const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_DRIVE_KD) : 0.0;
        double       desiredMag      = absErrorDeg * AUTON_DRIVE_KP - brakeD;
        desiredMag = clampPercent(desiredMag, AUTON_DRIVE_MIN_SPEED_PCT, effectiveMax);

        if (desiredMag > cmdMag) {
            if (cmdMag < AUTON_DRIVE_MIN_SPEED_PCT) {
                cmdMag = AUTON_DRIVE_MIN_SPEED_PCT;
            }
            cmdMag = slewToward(cmdMag, desiredMag, slewRatePps * dtSec);
        } else {
            cmdMag = desiredMag; // Immediate PD deceleration so robot stops right on target
        }

        const double baseOut = errSignDbl * cmdMag;

        // Heading-hold steering trim (IMU primary, wheel encoder sync fallback)
        double steerTrim = 0.0;
        if (imuAvailable()) {
            const double headingErr = holdHeadingDeg - getImuRotationDeg();
            steerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                     -AUTON_DRIVE_MAX_STEER_TRIM,
                                      AUTON_DRIVE_MAX_STEER_TRIM);
        } else {
            const double encDiff = leftSigned - rightSigned;
            steerTrim = clampPercent(-encDiff * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
        }

        const double leftOut  = clampPercent(baseOut + steerTrim, -100.0, 100.0);
        const double rightOut = clampPercent(baseOut - steerTrim, -100.0, 100.0);

        driveSide(leftAxle2,  leftAxle3,  leftOut);
        driveSide(rightAxle2, rightAxle3, rightOut);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Convenience wrapper if you ever want to plug in INCHES instead of centimeters
MoveResult autonDriveIn(double distanceInches,
                        double maxSpeedPct,
                        int    timeoutMs) {
    return autonDriveCm(distanceInches * CM_PER_INCH, maxSpeedPct, timeoutMs);
}

// Turn to an EXACT field heading in degrees (0 = start facing, +90 = right, -90 = left)
MoveResult autonTurnTo(double targetHeadingDeg,
                       double maxSpeedPct,
                       int    timeoutMs) {
    if (!canRunAutonomous()) return MoveResult::cancelled;

    const double deltaFallbackDeg = targetHeadingDeg - autonTrackedHeadingDeg;
    autonTrackedHeadingDeg = targetHeadingDeg;

    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs = Brain.Timer.time(msec);

    // Fallback encoder turn if Port 5 IMU is not connected/calibrated
    if (!imuAvailable()) {
        const double absDeg = (deltaFallbackDeg < 0.0) ? -deltaFallbackDeg : deltaFallbackDeg;
        if (absDeg < 0.5) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::reachedTarget;
        }
        const double turnSign     = (deltaFallbackDeg >= 0.0) ? 1.0 : -1.0;
        const double arcIn        = (absDeg / 360.0) * 3.14159265 * AUTON_TRACK_WIDTH_IN * AUTON_ENCODER_TURN_SCALE;
        const double targetEncDeg = driveInchesToMotorDeg(arcIn);
        const double startL       = getDriveSidePositionDeg(leftAxle2, leftAxle3);
        const double startR       = getDriveSidePositionDeg(rightAxle2, rightAxle3);
        double       cmdMag       = 0.0;

        while (true) {
            if (!canRunAutonomous()) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::cancelled;
            }
            maintainClawGrip();

            const double nowMs     = Brain.Timer.time(msec);
            const double dL        = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startL;
            const double dR        = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startR;
            const double turnedDeg = ((dL - dR) / 2.0) * turnSign;
            const double remDeg    = targetEncDeg - turnedDeg;

            if (remDeg <= 4.0) {
                stopAllDriveMotors(vex::brake);
                autonWait(AUTON_TURN_SETTLE_MS);
                return MoveResult::reachedTarget;
            }
            if (nowMs - startTimeMs >= timeoutMs) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::timedOut;
            }

            const double liftCap = maxSpeedPct * getAntiTipDriveMultiplier(getDr4bPositionDeg());
            const double effMax  = (liftCap < AUTON_TURN_MIN_SPEED_PCT) ? AUTON_TURN_MIN_SPEED_PCT : liftCap;
            const double desMag  = clampPercent(remDeg * 0.45, AUTON_TURN_MIN_SPEED_PCT, effMax);
            cmdMag = (desMag > cmdMag) ? slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec) : desMag;

            driveSide(leftAxle2,  leftAxle3,   turnSign * cmdMag);
            driveSide(rightAxle2, rightAxle3, -turnSign * cmdMag);
            wait(CONTROL_LOOP_DELAY_MS, msec);
        }
    }

    // Primary: Closed-loop IMU PID turn (Port 5)
    double prevError     = targetHeadingDeg - getImuRotationDeg();
    double filteredDeriv = 0.0;
    double integralTerm  = 0.0;
    double cmdMag        = 0.0;
    int    prevErrSign   = 0;
    int    settledMs     = 0;

    while (true) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::cancelled;
        }

        maintainClawGrip();

        const double nowMs    = Brain.Timer.time(msec);
        const double curRot   = getImuRotationDeg();
        const double error    = targetHeadingDeg - curRot;
        const double absError = (error < 0.0) ? -error : error;

        const double rawDeriv = (error - prevError) / dtSec;
        filteredDeriv         = 0.65 * filteredDeriv + 0.35 * rawDeriv;
        prevError             = error;

        if (absError <= AUTON_TURN_TOLERANCE_DEG) {
            stopAllDriveMotors(vex::brake);
            cmdMag = 0.0;
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= AUTON_TURN_SETTLE_MS) {
                return MoveResult::reachedTarget;
            }
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }
        settledMs = 0;

        if (nowMs - startTimeMs >= timeoutMs) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::timedOut;
        }

        const double errSignDbl = (error >= 0.0) ? 1.0 : -1.0;
        const int    errSign    = (error >= 0.0) ? 1 : -1;
        if (prevErrSign != 0 && errSign != prevErrSign) {
            integralTerm = 0.0;
            cmdMag       = 0.0;
        }
        prevErrSign = errSign;

        if (absError <= AUTON_TURN_INTEGRAL_ZONE) {
            integralTerm = clampPercent(integralTerm + error * AUTON_TURN_KI * dtSec,
                                        -AUTON_TURN_INTEGRAL_MAX_PCT,
                                         AUTON_TURN_INTEGRAL_MAX_PCT);
        } else {
            integralTerm = 0.0;
        }

        const double liftCap = maxSpeedPct * getAntiTipDriveMultiplier(getDr4bPositionDeg());
        const double effMax  = (liftCap < AUTON_TURN_MIN_SPEED_PCT) ? AUTON_TURN_MIN_SPEED_PCT : liftCap;

        // Direction ALWAYS follows error; D-term brakes smoothly and NEVER flips direction into oscillation
        const double velTowardTarget = -filteredDeriv * errSignDbl;
        const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_TURN_KD) : 0.0;
        const double iAlongErr       = integralTerm * errSignDbl;
        double       desMag          = absError * AUTON_TURN_KP + iAlongErr - brakeD;
        desMag = clampPercent(desMag, AUTON_TURN_MIN_SPEED_PCT, effMax);

        if (desMag > cmdMag) {
            if (cmdMag < AUTON_TURN_MIN_SPEED_PCT) {
                cmdMag = AUTON_TURN_MIN_SPEED_PCT;
            }
            cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec);
        } else {
            cmdMag = desMag;
        }

        const double signedTurn = errSignDbl * cmdMag;
        driveSide(leftAxle2,  leftAxle3,   signedTurn);
        driveSide(rightAxle2, rightAxle3, -signedTurn);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Relative turn in degrees (+ = RIGHT / clockwise, - = LEFT / counter-clockwise).
// Accumulates onto autonTrackedHeadingDeg so small errors never stack across turns!
MoveResult autonTurn(double deltaDeg,
                     double maxSpeedPct,
                     int    timeoutMs) {
    return autonTurnTo(autonTrackedHeadingDeg + deltaDeg, maxSpeedPct, timeoutMs);
}

// Simultaneous drive (cm) + DR4B lift (motor deg) helper to save time in 15s autonomous!
// Set liftStartAfterCm > 0 to drive that many cm first before the DR4B begins rising mid-drive.
void autonDriveAndLiftCm(double distanceCm,
                         double liftTargetDeg,
                         double liftStartAfterCm,
                         double driveSpeedPct,
                         int    timeoutMs) {
    if (!canRunAutonomous()) return;

    const double targetSignedDeg = driveCmToMotorDeg(distanceCm);
    const double liftTriggerDeg  = driveCmToMotorDeg(liftStartAfterCm < 0.0 ? 0.0 : liftStartAfterCm);
    const double startLeftDeg    = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double startRightDeg   = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    const double holdHeadingDeg  = autonTrackedHeadingDeg;
    const double dtSec           = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs     = Brain.Timer.time(msec);

    const double safeUpPct   = (AUTON_LIFT_UP_SPEED_PCT   < DR4B_PREC_MIN_UP_PCT)   ? DR4B_PREC_MIN_UP_PCT   : AUTON_LIFT_UP_SPEED_PCT;
    const double safeDownPct = (AUTON_LIFT_DOWN_SPEED_PCT < DR4B_PREC_MIN_DOWN_PCT) ? DR4B_PREC_MIN_DOWN_PCT : AUTON_LIFT_DOWN_SPEED_PCT;

    dr4bIsMoving = true;
    Dr4bMoveController liftCtrl;
    bool   liftStarted       = false;
    bool   driveDone         = ((distanceCm < 0.0 ? -distanceCm : distanceCm) < 0.2);
    double prevAvgSigned     = 0.0;
    double filteredVelDegSec = 0.0;
    double cmdMag            = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;
    double lastStallPos      = 0.0;
    double lastStallCheckMs  = startTimeMs;

    while (!driveDone || !liftStarted || !liftCtrl.done) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            stopDr4b(FAULT_STOP_MODE);
            dr4bIsMoving = false;
            return;
        }

        maintainClawGrip();

        const double leftSigned  = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg;
        const double rightSigned = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned   = (leftSigned + rightSigned) / 2.0;
        const double avgAbsDeg   = (avgSigned < 0.0) ? -avgSigned : avgSigned;

        if (!liftStarted && (avgAbsDeg >= liftTriggerDeg || driveDone)) {
            liftCtrl.init(liftTargetDeg,
                          safeUpPct,
                          safeDownPct,
                          DR4B_PREC_TOLERANCE_DEG,
                          DR4B_PREC_SETTLE_MS,
                          AUTON_LIFT_TIMEOUT_MS,
                          false,
                          true);
            liftStarted = true;
        }

        if (liftStarted && !liftCtrl.done) {
            liftCtrl.step(dtSec);
        }

        if (!driveDone) {
            const double nowMs       = Brain.Timer.time(msec);
            const double errorDeg    = targetSignedDeg - avgSigned;
            const double absErrorDeg = (errorDeg < 0.0) ? -errorDeg : errorDeg;

            const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
            filteredVelDegSec   = 0.65 * filteredVelDegSec + 0.35 * rawVel;
            prevAvgSigned       = avgSigned;

            if (absErrorDeg <= AUTON_DRIVE_TOLERANCE_DEG) {
                stopAllDriveMotors(vex::brake);
                cmdMag = 0.0;
                settledMs += CONTROL_LOOP_DELAY_MS;
                if (settledMs >= AUTON_DRIVE_SETTLE_MS) {
                    driveDone = true;
                }
            } else if (nowMs - startTimeMs >= timeoutMs) {
                stopAllDriveMotors(vex::brake);
                driveDone = true;
            } else {
                settledMs = 0;

                // Obstacle / wall stall protection
                if (nowMs - startTimeMs < AUTON_DRIVE_STALL_GRACE_MS) {
                    lastStallPos     = avgSigned;
                    lastStallCheckMs = nowMs;
                } else if (nowMs - lastStallCheckMs >= AUTON_DRIVE_STALL_WINDOW_MS) {
                    const double moved    = avgSigned - lastStallPos;
                    const double movedAbs = (moved < 0.0) ? -moved : moved;
                    if (movedAbs < AUTON_DRIVE_STALL_DEG) {
                        stopAllDriveMotors(vex::brake);
                        driveDone = true;
                        wait(CONTROL_LOOP_DELAY_MS, msec);
                        continue;
                    }
                    lastStallPos     = avgSigned;
                    lastStallCheckMs = nowMs;
                }

                const double liftDeg      = getDr4bPositionDeg();
                const double antiTipCap   = driveSpeedPct * getAntiTipDriveMultiplier(liftDeg);
                const double effectiveMax = (antiTipCap < AUTON_DRIVE_MIN_SPEED_PCT)
                                                ? AUTON_DRIVE_MIN_SPEED_PCT
                                                : antiTipCap;
                const double slewRatePps  = getAntiTipDriveSlewRate(liftDeg);

                const double errSignDbl   = (errorDeg >= 0.0) ? 1.0 : -1.0;
                const int    errSign      = (errorDeg >= 0.0) ? 1 : -1;
                if (prevErrSign != 0 && errSign != prevErrSign) {
                    cmdMag = 0.0;
                }
                prevErrSign = errSign;

                // Direction ALWAYS follows errorDeg; D-term only brakes and NEVER flips direction
                const double velTowardTarget = filteredVelDegSec * errSignDbl;
                const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_DRIVE_KD) : 0.0;
                double       desiredMag      = absErrorDeg * AUTON_DRIVE_KP - brakeD;
                desiredMag = clampPercent(desiredMag, AUTON_DRIVE_MIN_SPEED_PCT, effectiveMax);

                if (desiredMag > cmdMag) {
                    if (cmdMag < AUTON_DRIVE_MIN_SPEED_PCT) cmdMag = AUTON_DRIVE_MIN_SPEED_PCT;
                    cmdMag = slewToward(cmdMag, desiredMag, slewRatePps * dtSec);
                } else {
                    cmdMag = desiredMag;
                }

                const double baseOut = errSignDbl * cmdMag;
                double steerTrim = 0.0;
                if (imuAvailable()) {
                    const double headingErr = holdHeadingDeg - getImuRotationDeg();
                    steerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                             -AUTON_DRIVE_MAX_STEER_TRIM,
                                              AUTON_DRIVE_MAX_STEER_TRIM);
                } else {
                    steerTrim = clampPercent(-(leftSigned - rightSigned) * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
                }

                driveSide(leftAxle2,  leftAxle3,  clampPercent(baseOut + steerTrim, -100.0, 100.0));
                driveSide(rightAxle2, rightAxle3, clampPercent(baseOut - steerTrim, -100.0, 100.0));
            }
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    stopAllDriveMotors(vex::brake);
    dr4bIsMoving = false;
}

/* ========================================================================== */
/* ======= 15-SECOND AUTONOMOUS VALUES (PLUG IN YOUR NUMBERS HERE!) ========= */
/* ========================================================================== */
// Distances   : CENTIMETERS (cm). All constants below are positive magnitudes.
// Turns       : DEGREES. Positive (+) = turn RIGHT, Negative (-) = turn LEFT.
// Lift Heights: DR4B MOTOR DEGREES (0 = bottom, 650 = max; read "DR4B" on Brain).

// ---- Cone #1 (Preloaded in claw, DR4B starts lowered at 0 deg) ----
const double AUTON_S1_FWD_CM          = 38.0;   // Step 1:  Move forward (cm)
const double AUTON_S1_LIFT_AFTER_CM   = 10.0;   // Step 1b: Start lifting after driving this many cm
const double AUTON_S2_LIFT_DEG        = 200.0;  // Step 2:  Lift DR4B up (deg)
const double AUTON_S3_TURN_DEG        = -90.0;  // Step 3:  Turn 90 deg left (mirrored)
const double AUTON_S4_FWD_CM          = 39.0;   // Step 4:  Move forward to drop spot (cm)
const double AUTON_S5_LOWER_DEG       = 0.0;    // Step 5:  Lower DR4B all the way down before dropping (deg)
// Step 6: Drop cone #1 (opens claw fully & calibrates open zero)

// ---- Cone #2 (Back out, pick up second cone, turn right, score, back away) ----
const double AUTON_S7_BACK_CM         = 38.0;   // Step 7a: Move backwards away from goal (cm)
const double AUTON_S7_PICKUP_LIFT_DEG = 0.0;    // Step 7b: Lower DR4B to floor pickup height (deg)
const double AUTON_S8_TURN_DEG        = 90.0;   // Step 8:  Turn 90 deg right (mirrored)
const double AUTON_S9_FWD_CM          = 37.0;   // Step 9:  Move forward to second cone (cm)
// Step 10: Pick up cone #2 (closes claw)
const double AUTON_S11_LIFT_DEG       = 280.0;  // Step 11a: Lift DR4B with cone #2 (deg)
const double AUTON_S11_TURN_DEG       = 125.0;  // Step 11b: Turn right toward goal (deg, positive = right, mirrored)
const double AUTON_S12_FWD_CM         = 56.0;   // Step 12a: Move forward to drop spot (cm)
const double AUTON_S12_DROP_DEG       = 200.0;  // Step 12b: Lower DR4B to drop height (deg; match S11 if no lower)
// Step 13: Let go (open claw) & back up a bit
const double AUTON_S13_BACK_CM        = 30.0;   // Step 13:  Back up after release (cm)

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*                                                                           */
/*  Runs during the 15-second Autonomous period when enabled by Field        */
/*  Control. Driver controller inputs are disabled during this period.       */
/*---------------------------------------------------------------------------*/
void autonomous(void) {
    // Start with DR4B lowered (0 deg) and preloaded cone in claw
    autonBegin(true, 0.0);

    // Grab/cinch preloaded cone firmly right at t = 0
    autonClawClose();

    // --- Cone #1 ---
    // Step 1 & 2: Drive forward X cm, starting to lift after AUTON_S1_LIFT_AFTER_CM
    autonDriveAndLiftCm(AUTON_S1_FWD_CM, AUTON_S2_LIFT_DEG, AUTON_S1_LIFT_AFTER_CM);
    autonTurn(AUTON_S3_TURN_DEG);               // Step 3: Turn 90 deg left (mirrored)
    autonDriveCm(AUTON_S4_FWD_CM);              // Step 4: Move forward X cm
    autonLiftTo(AUTON_S5_LOWER_DEG);            // Step 5: Lower DR4B all the way down
    autonClawOpen();                            // Step 6: Drop cone #1

    // --- Cone #2 ---
    autonDriveCm(-AUTON_S7_BACK_CM);            // Step 7a: Move backwards X cm
    autonLiftTo(AUTON_S7_PICKUP_LIFT_DEG);      // Step 7b: Lower DR4B to pickup height
    autonTurn(AUTON_S8_TURN_DEG);               // Step 8:  Turn 90 deg right (mirrored)
    autonDriveCm(AUTON_S9_FWD_CM);              // Step 9:  Move forward X cm
    autonClawClose();                           // Step 10: Pick up cone #2
    autonLiftTo(AUTON_S11_LIFT_DEG);            // Step 11a: Lift cone #2
    autonTurn(AUTON_S11_TURN_DEG);              // Step 11b: Turn right X deg (mirrored)
    autonDriveCm(AUTON_S12_FWD_CM);             // Step 12a: Move forward X cm
    autonLiftTo(AUTON_S12_DROP_DEG);            // Step 12b: Lower to drop height
    autonClawOpen();                            // Step 13a: Let go
    autonDriveCm(-AUTON_S13_BACK_CM);           // Step 13b: Back up a bit, done!

    stopAllDriveMotors(vex::brake);
    autonActive = false;
}
