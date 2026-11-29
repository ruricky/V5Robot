#include "autonomous.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "drivetrain.h"
#include "claw.h"
#include "dr4b.h"
#include "robot_macros.h"

using namespace vex;

bool   imuCalibrated             = false;
double autonTrackedHeadingDeg    = 0.0;
double autonLastDriveRemainingCm = 0.0;

static double autonOriginLeftDeg  = 0.0;
static double autonOriginRightDeg = 0.0;

static double absDouble(double v) {
    return (v < 0.0) ? -v : v;
}

static double getAutonDriveSlewRate(double liftDeg) {
    const double ratio = getAntiTipHeightRatio(liftDeg);
    return AUTON_DRIVE_ACCEL_LOW_PPS -
           ratio * (AUTON_DRIVE_ACCEL_LOW_PPS - AUTON_DRIVE_ACCEL_HIGH_PPS);
}

bool imuAvailable() {
    return InertialSensor.installed() && imuCalibrated && !InertialSensor.isCalibrating();
}

double getImuRotationDeg() {
    return InertialSensor.rotation(degrees) * IMU_ROTATION_SIGN;
}

double driveCmToMotorDeg(double cm) {
    return driveInchesToMotorDeg((cm / CM_PER_INCH) * AUTON_DRIVE_DISTANCE_SCALE);
}

static double driveMotorDegToCm(double motorDeg) {
    const double degPerCm = driveCmToMotorDeg(1.0);
    return (degPerCm > 1e-6) ? (motorDeg / degPerCm) : 0.0;
}

// Measures actual straight-line wheel displacement (cm) from the starting origin recorded in autonBegin()
double getAutonDisplacementCm() {
    const double dL = getDriveSidePositionDeg(leftAxle2, leftAxle3)   - autonOriginLeftDeg;
    const double dR = getDriveSidePositionDeg(rightAxle2, rightAxle3) - autonOriginRightDeg;
    return driveMotorDegToCm((dL + dR) / 2.0);
}

// Wait while keeping claw grip maintenance active and respecting 15s auton end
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
    autonActive               = true;
    clawNeedsFullOpen         = startsPreloaded;
    clawIsMoving              = false;
    rotationIsMoving          = false;
    dr4bIsMoving              = false;
    dr4bIsHolding             = false;
    currentLeftDrivePct       = 0.0;
    currentRightDrivePct      = 0.0;
    currentRotationCmdPct     = 0.0;
    currentDr4bCmdPct         = 0.0;
    autonLastDriveRemainingCm = 0.0;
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

    // Record exact starting wheel encoder origin so Phase 2 realignment returns right to start line
    autonOriginLeftDeg  = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    autonOriginRightDeg = getDriveSidePositionDeg(rightAxle2, rightAxle3);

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

// Close claw firmly onto a cone (reuses adaptive contact detection + firm auton grip lock)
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

// Verifies the claw is still tightly gripping the cone; re-cinches immediately if any slip occurred
// (0 ms overhead when grip is already solid).
void autonEnsureClawGrip() {
    if (!canRunAutonomous() || !ClawMotor.installed()) return;
    if (clawState.isAtFirst() || !clawActiveGripEnabled) {
        autonClawClose();
        return;
    }
    if (getClawPositionDeg() < clawTightestPosDeg - 1.0) {
        clawIsMoving = true;
        engageFirmClawGrip();
        clawState.setAtFirst(false);
        clawIsMoving = false;
    } else {
        maintainClawGrip();
    }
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
    if (absDouble(clampedTarget - curPos) <= DR4B_PREC_TOLERANCE_DEG) {
        stopDr4b(DR4B_STOP_MODE);
        maintainClawGrip();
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
        const double distHome = absDouble(targetDeg - ROTATION_HOME_TARGET_DEG);
        const double distTurn = absDouble(targetDeg - ROTATION_TURNED_TARGET_DEG);
        rotationState.setAtFirst(distHome <= distTurn);
    }
    rotationIsMoving = false;
    return res;
}

// Smooth straight precision drive in CENTIMETERS (+ = forward, - = backward).
// Automatically holds IMU heading (with encoder-sync fallback), applies smooth accel/decel ramps,
// and scales speed/slew gently whenever the DR4B is raised.
MoveResult autonDriveCm(double distanceCm,
                        double maxSpeedPct,
                        int    timeoutMs,
                        double toleranceDeg) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double absCm = absDouble(distanceCm);
    if (absCm < 0.2) {
        autonLastDriveRemainingCm = 0.0;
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
    double steerTrim         = 0.0;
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

        const double nowMs       = Brain.Timer.time(msec);
        const double leftSigned  = getDriveSidePositionDeg(leftAxle2, leftAxle3)   - startLeftDeg;
        const double rightSigned = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned   = (leftSigned + rightSigned) / 2.0;
        const double errorDeg    = targetSignedDeg - avgSigned;
        const double absErrorDeg = absDouble(errorDeg);

        const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
        filteredVelDegSec   = 0.78 * filteredVelDegSec + 0.22 * rawVel;
        prevAvgSigned       = avgSigned;

        // Arrived inside tolerance band -> brake smoothly and confirm settle
        if (absErrorDeg <= toleranceDeg) {
            stopAllDriveMotors(vex::brake);
            cmdMag    = 0.0;
            steerTrim = 0.0;
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= AUTON_DRIVE_SETTLE_MS) {
                autonLastDriveRemainingCm = driveMotorDegToCm(absErrorDeg);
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
            const double movedAbs = absDouble(avgSigned - lastStallPos);
            if (movedAbs < AUTON_DRIVE_STALL_DEG) {
                stopAllDriveMotors(vex::brake);
                autonLastDriveRemainingCm = driveMotorDegToCm(absErrorDeg);
                return MoveResult::timedOut;
            }
            lastStallPos     = avgSigned;
            lastStallCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            stopAllDriveMotors(vex::brake);
            autonLastDriveRemainingCm = driveMotorDegToCm(absErrorDeg);
            return MoveResult::timedOut;
        }

        // Height-aware anti-tip cap + smooth accel/decel ramps
        const double liftDeg      = getDr4bPositionDeg();
        const double antiTipCap   = maxSpeedPct * getAntiTipDriveMultiplier(liftDeg);
        const double effectiveMax = (antiTipCap < AUTON_DRIVE_MIN_SPEED_PCT)
                                        ? AUTON_DRIVE_MIN_SPEED_PCT
                                        : antiTipCap;
        const double accelPps     = getAutonDriveSlewRate(liftDeg);
        const double decelPps     = accelPps * AUTON_DRIVE_DECEL_MULT;

        const double errSignDbl   = (errorDeg >= 0.0) ? 1.0 : -1.0;
        const int    errSign      = (errorDeg >= 0.0) ? 1 : -1;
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
            if (cmdMag < AUTON_DRIVE_START_PCT) {
                cmdMag = AUTON_DRIVE_START_PCT;
            }
            cmdMag = slewToward(cmdMag, desiredMag, accelPps * dtSec);
        } else {
            cmdMag = slewToward(cmdMag, desiredMag, decelPps * dtSec);
        }

        const double baseOut = errSignDbl * cmdMag;

        // Smooth heading-hold steering trim (scaled gently at low speed to avoid start/stop wiggle)
        double rawSteerTrim = 0.0;
        if (imuAvailable()) {
            const double headingErr = holdHeadingDeg - getImuRotationDeg();
            rawSteerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                        -AUTON_DRIVE_MAX_STEER_TRIM,
                                         AUTON_DRIVE_MAX_STEER_TRIM);
        } else {
            const double encDiff = leftSigned - rightSigned;
            rawSteerTrim = clampPercent(-encDiff * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
        }
        const double trimScale = clampPercent(cmdMag / 20.0, 0.35, 1.0);
        steerTrim = slewToward(steerTrim, rawSteerTrim * trimScale, AUTON_DRIVE_STEER_SLEW_PPS * dtSec);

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
                        int    timeoutMs,
                        double toleranceDeg) {
    return autonDriveCm(distanceInches * CM_PER_INCH, maxSpeedPct, timeoutMs, toleranceDeg);
}

// Drives smoothly back to the exact starting line recorded in autonBegin() (+ optional cm offset).
// Automatically compensates for all Phase 1 forward/back distances and any small per-step drift.
MoveResult autonReturnToStartLine(double targetOffsetCm,
                                  double maxSpeedPct,
                                  int    timeoutMs) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double currentDispCm = getAutonDisplacementCm();
    const double neededCm      = targetOffsetCm - currentDispCm;
    if (absDouble(neededCm) <= 0.35) {
        autonLastDriveRemainingCm = 0.0;
        stopAllDriveMotors(vex::brake);
        return MoveResult::reachedTarget;
    }
    return autonDriveCm(neededCm, maxSpeedPct, timeoutMs, AUTON_REALIGN_DRIVE_TOL_DEG);
}

// Smooth turn to an EXACT field heading in degrees (0 = start facing, +90 = right, -90 = left)
MoveResult autonTurnTo(double targetHeadingDeg,
                       double maxSpeedPct,
                       int    timeoutMs,
                       double toleranceDeg) {
    if (!canRunAutonomous()) return MoveResult::cancelled;

    const double deltaFallbackDeg = targetHeadingDeg - autonTrackedHeadingDeg;
    autonTrackedHeadingDeg = targetHeadingDeg;

    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs = Brain.Timer.time(msec);

    // Fallback encoder turn if Port 5 IMU is not connected/calibrated
    if (!imuAvailable()) {
        const double absDeg = absDouble(deltaFallbackDeg);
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
            const double dL        = getDriveSidePositionDeg(leftAxle2, leftAxle3)   - startL;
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
            const double desMag  = clampPercent(remDeg * 0.42, AUTON_TURN_MIN_SPEED_PCT, effMax);
            if (desMag > cmdMag) {
                if (cmdMag < AUTON_TURN_START_PCT) cmdMag = AUTON_TURN_START_PCT;
                cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec);
            } else {
                cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_DECEL_PPS * dtSec);
            }

            driveSide(leftAxle2,  leftAxle3,   turnSign * cmdMag);
            driveSide(rightAxle2, rightAxle3, -turnSign * cmdMag);
            wait(CONTROL_LOOP_DELAY_MS, msec);
        }
    }

    // Primary: Smooth Closed-Loop IMU PID Turn (Port 5)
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
        const double absError = absDouble(error);

        const double rawDeriv = (error - prevError) / dtSec;
        filteredDeriv         = 0.78 * filteredDeriv + 0.22 * rawDeriv;
        prevError             = error;

        if (absError <= toleranceDeg) {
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

        // Direction ALWAYS follows error; D-term brakes smoothly and I-term adds on top of min floor
        // so tiny 1-3 deg realignment trims smoothly overcome tile scrub without snapping
        const double velTowardTarget = -filteredDeriv * errSignDbl;
        const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_TURN_KD) : 0.0;
        double       pdMag           = absError * AUTON_TURN_KP - brakeD;
        if (pdMag < AUTON_TURN_MIN_SPEED_PCT) {
            pdMag = AUTON_TURN_MIN_SPEED_PCT;
        }
        const double iAlongErr = integralTerm * errSignDbl;
        const double desMag    = clampPercent(pdMag + (iAlongErr > 0.0 ? iAlongErr : 0.0),
                                              AUTON_TURN_MIN_SPEED_PCT,
                                              effMax);

        if (desMag > cmdMag) {
            if (cmdMag < AUTON_TURN_START_PCT) {
                cmdMag = AUTON_TURN_START_PCT;
            }
            cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec);
        } else {
            cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_DECEL_PPS * dtSec);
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
                     int    timeoutMs,
                     double toleranceDeg) {
    return autonTurnTo(autonTrackedHeadingDeg + deltaDeg, maxSpeedPct, timeoutMs, toleranceDeg);
}

// Simultaneous smooth drive (cm) + DR4B lift (motor deg) helper to save time in 15s autonomous!
// Set liftStartAfterCm > 0 to drive that many cm first before the DR4B begins rising mid-drive.
// Returns true when both drive and lift finish cleanly within safe tolerance.
bool autonDriveAndLiftCm(double distanceCm,
                         double liftTargetDeg,
                         double liftStartAfterCm,
                         double driveSpeedPct,
                         int    timeoutMs) {
    if (!canRunAutonomous()) return false;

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
    bool   driveDone         = (absDouble(distanceCm) < 0.2);
    double lastDriveErrDeg   = driveDone ? 0.0 : absDouble(targetSignedDeg);
    double prevAvgSigned     = 0.0;
    double filteredVelDegSec = 0.0;
    double cmdMag            = 0.0;
    double steerTrim         = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;
    double lastStallPos      = 0.0;
    double lastStallCheckMs  = startTimeMs;

    while (!driveDone || !liftStarted || !liftCtrl.done) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            stopDr4b(FAULT_STOP_MODE);
            dr4bIsMoving = false;
            return false;
        }

        maintainClawGrip();

        const double leftSigned  = getDriveSidePositionDeg(leftAxle2, leftAxle3)   - startLeftDeg;
        const double rightSigned = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned   = (leftSigned + rightSigned) / 2.0;
        const double avgAbsDeg   = absDouble(avgSigned);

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
            const double absErrorDeg = absDouble(errorDeg);
            lastDriveErrDeg          = absErrorDeg;

            const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
            filteredVelDegSec   = 0.78 * filteredVelDegSec + 0.22 * rawVel;
            prevAvgSigned       = avgSigned;

            if (absErrorDeg <= AUTON_DRIVE_TOLERANCE_DEG) {
                stopAllDriveMotors(vex::brake);
                cmdMag    = 0.0;
                steerTrim = 0.0;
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
                    const double movedAbs = absDouble(avgSigned - lastStallPos);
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
                const double accelPps     = getAutonDriveSlewRate(liftDeg);
                const double decelPps     = accelPps * AUTON_DRIVE_DECEL_MULT;

                const double errSignDbl   = (errorDeg >= 0.0) ? 1.0 : -1.0;
                const int    errSign      = (errorDeg >= 0.0) ? 1 : -1;
                if (prevErrSign != 0 && errSign != prevErrSign) {
                    cmdMag = 0.0;
                }
                prevErrSign = errSign;

                const double velTowardTarget = filteredVelDegSec * errSignDbl;
                const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_DRIVE_KD) : 0.0;
                double       desiredMag      = absErrorDeg * AUTON_DRIVE_KP - brakeD;
                desiredMag = clampPercent(desiredMag, AUTON_DRIVE_MIN_SPEED_PCT, effectiveMax);

                if (desiredMag > cmdMag) {
                    if (cmdMag < AUTON_DRIVE_START_PCT) cmdMag = AUTON_DRIVE_START_PCT;
                    cmdMag = slewToward(cmdMag, desiredMag, accelPps * dtSec);
                } else {
                    cmdMag = slewToward(cmdMag, desiredMag, decelPps * dtSec);
                }

                const double baseOut = errSignDbl * cmdMag;
                double rawSteerTrim  = 0.0;
                if (imuAvailable()) {
                    const double headingErr = holdHeadingDeg - getImuRotationDeg();
                    rawSteerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                                -AUTON_DRIVE_MAX_STEER_TRIM,
                                                 AUTON_DRIVE_MAX_STEER_TRIM);
                } else {
                    rawSteerTrim = clampPercent(-(leftSigned - rightSigned) * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
                }
                const double trimScale = clampPercent(cmdMag / 20.0, 0.35, 1.0);
                steerTrim = slewToward(steerTrim, rawSteerTrim * trimScale, AUTON_DRIVE_STEER_SLEW_PPS * dtSec);

                driveSide(leftAxle2,  leftAxle3,  clampPercent(baseOut + steerTrim, -100.0, 100.0));
                driveSide(rightAxle2, rightAxle3, clampPercent(baseOut - steerTrim, -100.0, 100.0));
            }
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    stopAllDriveMotors(vex::brake);
    dr4bIsMoving              = false;
    autonLastDriveRemainingCm = driveMotorDegToCm(lastDriveErrDeg);

    const double clampedLiftTarget = clampPercent(liftTargetDeg, 0.0, DR4B_MAX_LIMIT_DEG);
    const bool   liftOk            = absDouble(getDr4bPositionDeg() - clampedLiftTarget) <= AUTON_DROP_MAX_LIFT_ERR_DEG;
    const bool   driveOk           = autonLastDriveRemainingCm <= AUTON_DROP_MAX_POS_ERR_CM;
    return driveOk && liftOk;
}

/* ========================================================================== */
/* ======= SLOT 2 "V5Robot_Mirrored" - 15-SECOND AUTONOMOUS VALUES ========== */
/* ========================================================================== */
// Mirrored (left-turn) 15-second match autonomous for Slot 2 (with 37 deg right end turn).
//
// UNITS & SIGNS:
//   Distances   : CENTIMETERS (cm) — set to 0.0 to skip any drive step
//   Turns       : DEGREES — Positive (+) = turn RIGHT, Negative (-) = turn LEFT
//   Lift Heights: ABSOLUTE DR4B MOTOR DEGREES (0.0 = bottom, 650.0 = max)
//                 Read live "DR4B" angle right off the V5 Brain screen!

// ============================================================================
// PHASE 1: OPENING SEQUENCE (Before lining up & scoring Cone #1)
//   Order: 1) DR4B up -> 2) Forward -> 3) Lower DR4B all the way down
//          -> 4) Back -> 5) DR4B up again
// ============================================================================
const double TEST_OPEN_LIFT1_DEG      = 200.0;  // Step 1: Lift DR4B up first (deg)
const double TEST_OPEN_FWD_CM         = 8.0;    // Step 2: Drive forward (cm, positive)
const double TEST_OPEN_LOWER_DEG      = 0.0;    // Step 3: Lower DR4B all the way down (deg)
const double TEST_OPEN_BACK_CM        = 10.0;   // Step 4: Drive backward (cm, positive)
const double TEST_OPEN_LIFT2_DEG      = 200.0;  // Step 5: Lift DR4B up again (deg)

// ============================================================================
// PHASE 2: SAFE DR4B-FIRST REALIGNMENT BACK TO EXACT STARTING SPOT
//   Order: 1) Confirm/align DR4B height FIRST (prevents snagging!)
//          2) Square heading to 0.0 deg (+/-0.8 deg)
//          3) Auto-return to exact encoder starting line (+/-0.3 cm)
//          4) Quick final heading lock + verify cone grip
// ============================================================================
const double TEST_REALIGN_LIFT_DEG    = TEST_OPEN_LIFT2_DEG; // Keep DR4B at lifted clearance height while lining up (set 0.0 to lower instead)
const double TEST_REALIGN_HEADING_DEG = 0.0;                 // Square back up to exact start heading (0.0 deg)
const double TEST_REALIGN_OFFSET_CM   = 0.0;                 // Extra fine trim from exact start line (+ fwd / - back; 0.0 = exact origin)

// ============================================================================
// PHASE 3: SCORE PRELOADED CONE #1 (Mirrored / Left Turn + 37 deg Right End Turn)
// ============================================================================
const double AUTON_S1_FWD_CM          = 38.0;   // Step 1:  Move forward (cm)
const double AUTON_S1_LIFT_AFTER_CM   = 10.0;   // Step 1b: Start lifting after driving this many cm
const double AUTON_S2_LIFT_DEG        = 200.0;  // Step 2:  Lift DR4B up (deg)
const double AUTON_S3_TURN_DEG        = -90.0;  // Step 3:  Turn 90 deg left (mirrored)
const double AUTON_S4_FWD_CM          = 39.0;   // Step 4:  Move forward to drop spot (cm)
const double AUTON_S5_LOWER_DEG       = 0.0;    // Step 5:  Lower DR4B all the way down before dropping (deg)
// Step 6: Drop preloaded cone #1 (ONLY opens after confirming exact drop spot!)
const double AUTON_S6_BACK_CM         = 32.0;   // Step 6b: Back away slightly after drop (cm; 0.0 to stay put)
const double AUTON_S7_END_TURN_DEG    = 37.0;   // Step 7:  Final turn at the end (+ = right, - = left; 0.0 to skip)

/*---------------------------------------------------------------------------*/
/*                        Slot 2 Mirrored Autonomous                         */
/*                                                                           */
/*  DR4B up -> Fwd -> DR4B down -> Back -> DR4B up -> Line up -> Score #1    */
/*  + 37 deg right end turn. Smooth motion; verified drop-spot claw guard.   */
/*---------------------------------------------------------------------------*/
void autonomous(void) {
    // Start with DR4B lowered (0 deg), record exact start origin, and lock preloaded cone in claw
    autonBegin(true, 0.0);

    // Grab/cinch preloaded cone firmly right at t = 0 (stays locked at 80% hold + auto re-cinch)
    autonClawClose();

    // ========================================================================
    // PHASE 1: DR4B UP -> FORWARD -> DR4B ALL THE WAY DOWN -> BACK -> UP AGAIN
    // ========================================================================
    autonLiftTo(TEST_OPEN_LIFT1_DEG);           // 1. Lift DR4B up first
    autonDriveCm(TEST_OPEN_FWD_CM);             // 2. Drive forward smoothly
    autonLiftTo(TEST_OPEN_LOWER_DEG);           // 3. Lower DR4B all the way down
    autonDriveCm(-TEST_OPEN_BACK_CM);           // 4. Drive backward smoothly
    autonLiftTo(TEST_OPEN_LIFT2_DEG);           // 5. Lift DR4B up again

    // ========================================================================
    // PHASE 2: ALIGN DR4B HEIGHT FIRST, THEN ACCURATELY REALIGN ROBOT
    // ========================================================================
    // 1. Ensure DR4B is at safe clearance height BEFORE moving/turning the chassis
    autonLiftTo(TEST_REALIGN_LIFT_DEG);

    // 2. Square robot heading back to exact start heading (+/-0.8 deg)
    autonTurnTo(TEST_REALIGN_HEADING_DEG,
                AUTON_REALIGN_TURN_SPEED_PCT,
                AUTON_TURN_TIMEOUT_MS,
                AUTON_REALIGN_HEADING_TOL_DEG);

    // 3. Drive smoothly back to exact encoder-tracked starting line (+/-0.3 cm)
    autonReturnToStartLine(TEST_REALIGN_OFFSET_CM, AUTON_REALIGN_DRIVE_SPEED_PCT);

    // 4. Final tight heading lock (+/-0.8 deg) in case backing up shifted heading slightly
    autonTurnTo(TEST_REALIGN_HEADING_DEG,
                AUTON_REALIGN_TURN_SPEED_PCT,
                AUTON_TURN_TIMEOUT_MS,
                AUTON_REALIGN_HEADING_TOL_DEG);

    // 5. Confirm cone grip is still 100% locked before starting Cone #1 run (0 ms if tight)
    autonEnsureClawGrip();

    // ========================================================================
    // PHASE 3: SCORE PRELOADED CONE #1 (Verified Drop-Spot Guard)
    // ========================================================================
    const bool s1Ok = autonDriveAndLiftCm(AUTON_S1_FWD_CM,
                                          AUTON_S2_LIFT_DEG,
                                          AUTON_S1_LIFT_AFTER_CM);

    const MoveResult s3Res = autonTurn(AUTON_S3_TURN_DEG);   // Step 3: Smooth 90 deg turn
    const MoveResult s4Res = autonDriveCm(AUTON_S4_FWD_CM);  // Step 4: Smooth drive to drop spot
    const double     s4RemCm = autonLastDriveRemainingCm;

    // Step 5: Lower DR4B smoothly to drop height while still gripping cone tightly
    const MoveResult s5Res = autonLiftTo(AUTON_S5_LOWER_DEG);

    // Drop-spot safety check: ONLY open the claw if we actually arrived at the drop spot!
    // Never release the preloaded cone anywhere else if blocked, bumped, or cut short.
    const double headingErrAbs = imuAvailable()
                                     ? absDouble(autonTrackedHeadingDeg - getImuRotationDeg())
                                     : ((s3Res == MoveResult::reachedTarget) ? 0.0 : 999.0);
    const double liftErrAbs    = absDouble(getDr4bPositionDeg() - AUTON_S5_LOWER_DEG);

    const bool atDropSpot = canRunAutonomous() &&
                            s1Ok &&
                            (s3Res != MoveResult::cancelled) &&
                            (s4Res != MoveResult::cancelled) &&
                            (s5Res != MoveResult::cancelled) &&
                            (headingErrAbs <= AUTON_DROP_MAX_HEADING_ERR) &&
                            (s4RemCm       <= AUTON_DROP_MAX_POS_ERR_CM) &&
                            (liftErrAbs    <= AUTON_DROP_MAX_LIFT_ERR_DEG);

    if (atDropSpot) {
        stopAllDriveMotors(vex::brake);
        autonWait(AUTON_PRE_DROP_SETTLE_MS);    // Brief steady pause so cone drops straight down
        autonClawOpen();                        // Step 6: Drop preloaded cone #1 at exact spot
        autonDriveCm(-AUTON_S6_BACK_CM);        // Step 6b: Back away cleanly
        autonTurn(AUTON_S7_END_TURN_DEG);       // Step 7: Turn 37 deg right at the end
    } else {
        // Not at the verified drop spot -> keep holding the cone firmly instead of dropping it early
        autonEnsureClawGrip();
    }

    stopAllDriveMotors(vex::brake);
    autonActive = false;
}
