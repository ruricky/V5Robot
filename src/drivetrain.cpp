#include "drivetrain.h"
#include "robot_settings.h"
#include "robot_config.h"

using namespace vex;

int           speedLevel              = DRIVE_FAST_SPEED_LEVEL; // 1 = 10%, 2 = 20%, ..., 10 = 100%
int           driveSpeedPercent       = speedLevel * 10;
double        currentLeftDrivePct     = 0.0;
double        currentRightDrivePct    = 0.0;
volatile bool driveReversed           = false;
static double lastDriveReversePressMs = 0.0;

double getAntiTipHeightRatio(double liftDeg) {
    if (liftDeg <= ANTITIP_START_HEIGHT_DEG) return 0.0;
    if (liftDeg >= ANTITIP_MAX_HEIGHT_DEG)   return 1.0;
    return (liftDeg - ANTITIP_START_HEIGHT_DEG) /
           (ANTITIP_MAX_HEIGHT_DEG - ANTITIP_START_HEIGHT_DEG);
}

double getAntiTipDriveMultiplier(double liftDeg) {
    const double ratio = getAntiTipHeightRatio(liftDeg);
    return 1.0 - ratio * (1.0 - ANTITIP_MIN_SPEED_MULTIPLIER);
}

double getAntiTipDriveSlewRate(double liftDeg) {
    const double ratio = getAntiTipHeightRatio(liftDeg);
    return DRIVE_SLEW_LOW_PCT_PER_SEC -
           ratio * (DRIVE_SLEW_LOW_PCT_PER_SEC - DRIVE_SLEW_HIGH_PCT_PER_SEC);
}

int applyDeadband(int value) {
    if (value > -DEADBAND && value < DEADBAND) {
        return 0;
    }
    return value;
}

void configureDriveMotor(motor &m) {
    // Coast when stopped so wheels roll freely
    m.setStopping(vex::coast);
}

void driveSide(motor &motorA, motor &motorB, double speed) {
    const double mag = (speed < 0.0) ? -speed : speed;
    if (mag < 1.0) {
        motorA.stop(vex::coast);
        motorB.stop(vex::coast);
        return;
    }
    directionType dir = (speed > 0.0) ? directionType::fwd : directionType::rev;
    motorA.spin(dir, mag, velocityUnits::pct);
    motorB.spin(dir, mag, velocityUnits::pct);
}

double getDriveSidePositionDeg(motor &m1, motor &m2) {
    double sum = 0.0;
    int    cnt = 0;
    if (m1.installed()) { sum += m1.position(degrees); cnt++; }
    if (m2.installed()) { sum += m2.position(degrees); cnt++; }
    return (cnt > 0) ? (sum / cnt) : 0.0;
}

double driveInchesToMotorDeg(double inches) {
    const double wheelCircumferenceIn = 3.14159265 * DRIVE_WHEEL_DIAMETER_IN;
    return (inches / wheelCircumferenceIn) * 360.0 * DRIVE_GEAR_RATIO;
}

double driveMotorDegToInches(double motorDeg) {
    const double wheelCircumferenceIn = 3.14159265 * DRIVE_WHEEL_DIAMETER_IN;
    return (motorDeg / (360.0 * DRIVE_GEAR_RATIO)) * wheelCircumferenceIn;
}

void stopAllDriveMotors(brakeType mode) {
    leftAxle2.stop(mode);
    leftAxle3.stop(mode);
    rightAxle2.stop(mode);
    rightAxle3.stop(mode);
}

void restoreDriveCoastMode() {
    configureDriveMotor(leftAxle2);
    configureDriveMotor(leftAxle3);
    configureDriveMotor(rightAxle2);
    configureDriveMotor(rightAxle3);
    stopAllDriveMotors(vex::coast);
    currentLeftDrivePct  = 0.0;
    currentRightDrivePct = 0.0;
}

void updateSpeedDisplay() {
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("Spd:%2d %3d%% [%s] ",
                             speedLevel, driveSpeedPercent, driveReversed ? "REV" : "FWD");
}

void increaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel < 10) {
        speedLevel++;
        driveSpeedPercent = speedLevel * 10;
        updateSpeedDisplay();
    }
}

void decreaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel > 1) {
        speedLevel--;
        driveSpeedPercent = speedLevel * 10;
        updateSpeedDisplay();
    }
}

void setDriveSpeedFast() {
    if (!canRunDriverControl()) return;
    speedLevel        = DRIVE_FAST_SPEED_LEVEL;
    driveSpeedPercent = speedLevel * 10;
    updateSpeedDisplay();
}

void setDriveSpeedSlow() {
    if (!canRunDriverControl()) return;
    speedLevel        = DRIVE_SLOW_SPEED_LEVEL;
    driveSpeedPercent = speedLevel * 10;
    updateSpeedDisplay();
}

void resetDriveDirection() {
    driveReversed           = false;
    lastDriveReversePressMs = 0.0;
}

// Double-tap Button A within DRIVE_REVERSE_DOUBLE_CLICK_MS (1s) to reverse drivetrain direction
void onDriveReverseAPressed() {
    if (!canRunDriverControl()) return;

    const double nowMs = Brain.Timer.time(msec);
    if (lastDriveReversePressMs > 0.0 &&
        (nowMs - lastDriveReversePressMs) <= DRIVE_REVERSE_DOUBLE_CLICK_MS) {
        driveReversed           = !driveReversed;
        lastDriveReversePressMs = 0.0;
        updateSpeedDisplay();
        Controller1.rumble(driveReversed ? ".." : ".");
    } else {
        lastDriveReversePressMs = nowMs;
    }
}
