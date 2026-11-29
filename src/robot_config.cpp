#include "robot_config.h"
#include "dr4b.h"

using namespace vex;

// Global instances
brain       Brain;
controller  Controller1 = controller(primary);
competition Competition;

// Left side motors: ports 2 and 3 (REVERSED from original to swap front/back)
motor leftAxle2(vex::PORT2, gearSetting::ratio18_1, false);
motor leftAxle3(vex::PORT3, gearSetting::ratio18_1, false);

// Right side motors: ports 12 and 13 (REVERSED from original to swap front/back)
motor rightAxle2(vex::PORT12, gearSetting::ratio18_1, true);
motor rightAxle3(vex::PORT13, gearSetting::ratio18_1, true);

// Mechanism motors & sensors
motor    ClawMotor      = motor(CLAW_MOTOR_PORT,     CLAW_MOTOR_REVERSED);
motor    RotationMotor  = motor(ROTATION_MOTOR_PORT, ROTATION_MOTOR_REVERSED);
motor    Dr4bLeftMotor  = motor(DR4B_LEFT_MOTOR_PORT,  gearSetting::ratio18_1, DR4B_LEFT_MOTOR_REVERSED);
motor    Dr4bRightMotor = motor(DR4B_RIGHT_MOTOR_PORT, gearSetting::ratio18_1, DR4B_RIGHT_MOTOR_REVERSED);
inertial InertialSensor = inertial(INERTIAL_SENSOR_PORT);

// Controller button mappings
const controller::button &SPEED_UP_BUTTON        = Controller1.ButtonUp;
const controller::button &SPEED_DOWN_BUTTON      = Controller1.ButtonDown;
const controller::button &SPEED_FAST_BUTTON      = Controller1.ButtonR2;
const controller::button &SPEED_SLOW_BUTTON      = Controller1.ButtonL2;

const controller::button &CLAW_TOGGLE_BUTTON     = Controller1.ButtonX;
const controller::button &ROTATION_TOGGLE_BUTTON = Controller1.ButtonY;
const controller::button &ROTATION_HOME_BUTTON   = Controller1.ButtonB;
const controller::button &ROTATION_LEFT_BUTTON   = Controller1.ButtonLeft;
const controller::button &ROTATION_RIGHT_BUTTON  = Controller1.ButtonRight;

const controller::button &DR4B_UP_BUTTON         = Controller1.ButtonR1; // Hold to lift DR4B up
const controller::button &DR4B_DOWN_BUTTON       = Controller1.ButtonL1; // Hold to lower DR4B down

const controller::button &DRIVE_REVERSE_BUTTON   = Controller1.ButtonA;  // Double-tap (<=1s) to reverse drivetrain
// const controller::button &MACRO_PUSH_BUTTON   = Controller1.ButtonA;  // Macro 2: Bar-Push (commented out)

bool devicesReadyOnBoot = false;

// Returns true only when field control (or standalone mode) allows Driver Control
bool canRunDriverControl() {
    return Competition.isEnabled() && Competition.isDriverControl();
}

// Returns true only during an active Autonomous period
bool canRunAutonomous() {
    return Competition.isEnabled() && Competition.isAutonomous();
}

double slewToward(double current, double target, double maxStep) {
    if (target > current + maxStep) return current + maxStep;
    if (target < current - maxStep) return current - maxStep;
    return target;
}

double clampPercent(double value, double minVal, double maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

double initialSensorPosition(double firstTarget,
                             double secondTarget,
                             bool startsAtFirst) {
    return startsAtFirst ? firstTarget : secondTarget;
}

double clampedControlPercent(double error,
                             double gain,
                             double minSpeed,
                             double maxSpeed) {
    double speed = (error < 0.0 ? -error : error) * gain;
    if (speed < minSpeed) speed = minSpeed;
    if (speed > maxSpeed) speed = maxSpeed;
    return speed;
}

void showControllerLine(int row, const char *message) {
    Controller1.Screen.setCursor(row, 1);
    Controller1.Screen.print("%-19s", message);
}

MoveResult moveUsingMotorEncoder(motor    &mechanismMotor,
                                 double    targetDegrees,
                                 double    proportionalGain,
                                 double    minimumSpeedPercent,
                                 double    maximumSpeedPercent,
                                 brakeType reachedStopMode,
                                 bool      stallCountsAsReached) {
    const double startTimeMs = Brain.Timer.time(msec);

    double lastPos        = mechanismMotor.position(degrees);
    double lastPosCheckMs = startTimeMs;

    while (true) {
        if (!Competition.isEnabled()) {
            mechanismMotor.stop(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        if (!mechanismMotor.installed()) {
            mechanismMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double currentPos   = mechanismMotor.position(degrees);
        const double errorDegrees = targetDegrees - currentPos;

        if ((errorDegrees < 0.0 ? -errorDegrees : errorDegrees) <= TARGET_TOLERANCE_DEG) {
            mechanismMotor.stop(reachedStopMode);
            return MoveResult::reachedTarget;
        }

        const double nowMs = Brain.Timer.time(msec);
        if (nowMs - lastPosCheckMs >= STALL_TIME_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                mechanismMotor.stop(reachedStopMode);
                if (stallCountsAsReached) {
                    return MoveResult::reachedTarget;
                }
                return MoveResult::timedOut;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            mechanismMotor.stop(FAULT_STOP_MODE);
            return MoveResult::timedOut;
        }

        const double speedPercent =
            clampedControlPercent(errorDegrees,
                                  proportionalGain,
                                  minimumSpeedPercent,
                                  maximumSpeedPercent);

        if (errorDegrees > 0.0) {
            mechanismMotor.spin(forward, speedPercent, percent);
        } else {
            mechanismMotor.spin(reverse, speedPercent, percent);
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

bool allDevicesInstalled() {
    return ClawMotor.installed() &&
           RotationMotor.installed() &&
           dr4bDevicesInstalled();
}

void showMissingDevices() {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 25,  "DEVICE ERROR - check ports:");
    Brain.Screen.printAt(10, 55,  false, "P1  claw motor:  %s",
                         ClawMotor.installed()      ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 80,  false, "P10 turn motor:  %s",
                         RotationMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 105, false, "P16 DR4B left:   %s",
                         Dr4bLeftMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 130, false, "P6  DR4B right:  %s",
                         Dr4bRightMotor.installed() ? "OK" : "MISSING");

    Controller1.Screen.clearScreen();
    showControllerLine(1, "DEVICE ERROR");
    showControllerLine(2, "Check P1/10");
    showControllerLine(3, "and P16/6 DR4B");
    Controller1.rumble("---");
}
