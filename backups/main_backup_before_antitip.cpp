/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Project:      Team 43093 WARRIOR BOTS - V5 Competition Code             */
/*    Description:  VEX V5 Competition Template (pre_auton / autonomous /     */
/*                  usercontrol) for Drivetrain, DR4B Lift, Adaptive Claw,    */
/*                  and Wrist Rotation. Total motor power: 77W (<= 88W R12).  */
/*    Author:       Rurik Garrett                                             */
/*----------------------------------------------------------------------------*/
#include "vex.h"

using namespace vex;

// Global instances
brain       Brain;
controller  Controller1 = controller(primary);
competition Competition;

// Returns true only when field control (or standalone mode) allows Driver Control
bool canRunDriverControl() {
    return Competition.isEnabled() && Competition.isDriverControl();
}

/* ========================================================================== */
/* ===================== DRIVETRAIN SETTINGS ================================ */
/* ========================================================================== */

// Left side motors: ports 2 and 3 (REVERSED from original to swap front/back)
motor leftAxle2(vex::PORT2, gearSetting::ratio18_1, false);
motor leftAxle3(vex::PORT3, gearSetting::ratio18_1, false);

// Right side motors: ports 12 and 13 (REVERSED from original to swap front/back)
motor rightAxle2(vex::PORT12, gearSetting::ratio18_1, true);
motor rightAxle3(vex::PORT13, gearSetting::ratio18_1, true);

// Ignore small joystick values so sticks center cleanly
const int DEADBAND = 5;

// Speed level: 1 = 10%, 2 = 20%, ... 10 = 100%
int speedLevel = 10;

int applyDeadband(int value) {
    if (value > -DEADBAND && value < DEADBAND) {
        return 0;
    }
    return value;
}

void configureDriveMotor(motor& m) {
    // Coast when stopped so wheels roll freely
    m.setStopping(vex::coast);
}

void driveSide(motor& motorA, motor& motorB, int speed) {
    if (speed == 0) {
        motorA.stop(vex::coast);
        motorB.stop(vex::coast);
        return;
    }
    directionType dir = (speed > 0) ? directionType::fwd : directionType::rev;
    int power = (speed > 0) ? speed : -speed;
    motorA.spin(dir, power, velocityUnits::pct);
    motorB.spin(dir, power, velocityUnits::pct);
}

void updateSpeedDisplay() {
    Controller1.Screen.clearLine(3);
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("Speed: Lvl %d (%d%%)", speedLevel, speedLevel * 10);
}

void increaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel < 10) {
        speedLevel++;
        updateSpeedDisplay();
    }
}

void decreaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel > 1) {
        speedLevel--;
        updateSpeedDisplay();
    }
}

/* ========================================================================== */
/* ===================== CLAW & ROTATION SETTINGS =========================== */
/* ========================================================================== */

// ---- Smart Ports ----
// const int CLAW_MOTOR_PORT = PORT8;
// const int CLAW_SENSOR_PORT = PORT6;
// const int ROTATION_MOTOR_PORT = PORT7;

// ---- Direction corrections ----
// const bool CLAW_MOTOR_REVERSED = false;
// const bool CLAW_SENSOR_REVERSED = false;
// const bool ROTATION_MOTOR_REVERSED = false;

// ---- Buttons ----
// const controller::button &CLAW_TOGGLE_BUTTON     = Controller1.ButtonX;
// const controller::button &ROTATION_TOGGLE_BUTTON = Controller1.ButtonY;
// const controller::button &ROTATION_HOME_BUTTON   = Controller1.ButtonB;

// ---- Claw target positions & adaptive grip ----
// const double CLAW_OPEN_TARGET_DEG   = 0.0;
// const double CLAW_MAX_CLOSE_DEG     = 360.0; // Max motor rotation when closing empty
// const bool   CLAW_STARTS_OPEN       = true;

// ---- Rotation motor encoder target positions ----
// const double ROTATION_HOME_TARGET_DEG   = 0.0;
// const double ROTATION_TURNED_TARGET_DEG = 180.0;
// const bool   ROTATION_STARTS_HOME       = true;

// ---- Claw tuning & adaptive grip detection ----
// const double CLAW_MAX_SPEED_PERCENT   = 65.0;
// const double CLAW_CLOSE_SPEED_PERCENT = 65.0;
// const int    CLAW_HOLD_TORQUE_PERCENT = 50;  // Continuous grip torque so 5.5W motor doesn't overheat
// const double CLAW_GRIP_STALL_DEG      = 1.5; // Jaws considered gripped if < 1.5 deg movement
// const int    CLAW_GRIP_DETECT_MS      = 150; // Window after spin-up to confirm object contact
// const int    CLAW_SPINUP_GRACE_MS     = 250; // Initial spin-up time so motor always starts moving

// ---- Rotation tuning ----
// const double ROTATION_KP                   = 0.50;
// const double ROTATION_MIN_SPEED_PERCENT    = 12.0;
// const double ROTATION_MAX_SPEED_PERCENT    = 50.0;
// const double ROTATION_MANUAL_SPEED_PERCENT = 50.0;

// ---- Stall / grip detection ----
const double STALL_POSITION_THRESHOLD_DEG = 1.0;
const int    STALL_TIME_MS                = 250;

// ---- Shared accuracy and safety ----
const double    TARGET_TOLERANCE_DEG     = 2.0;
const int       MOVEMENT_TIMEOUT_MS      = 3500;
const int       CONTROL_LOOP_DELAY_MS    = 10;
const int       TELEMETRY_UPDATE_MS      = 200;
const int       MOTOR_MAX_TORQUE_PERCENT = 100;
// const brakeType TARGET_STOP_MODE         = hold;
const brakeType FAULT_STOP_MODE          = brake;

/* ========================================================================== */
/* ===================== DR4B LIFT SETTINGS ================================= */
/* ========================================================================== */

// ---- Smart Ports ----
const int DR4B_LEFT_MOTOR_PORT  = PORT16;
const int DR4B_RIGHT_MOTOR_PORT = PORT6;

// ---- Direction corrections (Reversed so Up is Up and Down is Down) ----
const bool DR4B_LEFT_MOTOR_REVERSED  = true;
const bool DR4B_RIGHT_MOTOR_REVERSED = false;

// ---- Buttons ----
const controller::button &DR4B_UP_BUTTON           = Controller1.ButtonR1;
const controller::button &DR4B_DOWN_BUTTON         = Controller1.ButtonR2;
const controller::button &DR4B_STEP_UP_BUTTON      = Controller1.ButtonL1; // Next height up (0 -> H1 -> H2 -> H3 -> H4)
const controller::button &DR4B_STEP_DOWN_BUTTON    = Controller1.ButtonL2; // Next height down (H4 -> H3 -> H2 -> H1 -> 0)
const controller::button &DR4B_CYCLE_HEIGHT_BUTTON = Controller1.ButtonA;  // Cycle through the 4 heights (H1 -> H2 -> H3 -> H4)

// ---- Built-in encoder target positions: Zero point + 4 varying heights (degrees) ----
const double DR4B_BOTTOM_TARGET_DEG = 0.0;   // Preset 0: Bottom / Zero Point
const double DR4B_HEIGHT_1_DEG      = 150.0; // Preset 1: Low height
const double DR4B_HEIGHT_2_DEG      = 300.0; // Preset 2: Mid-Low height
const double DR4B_HEIGHT_3_DEG      = 450.0; // Preset 3: Mid-High height
const double DR4B_HEIGHT_4_DEG      = 600.0; // Preset 4: High / Max preset height
const double DR4B_MAX_LIMIT_DEG     = 650.0; // Soft upper ceiling for manual R1

const int DR4B_NUM_PRESETS = 5;
const double DR4B_PRESET_TARGETS[DR4B_NUM_PRESETS] = {
    DR4B_BOTTOM_TARGET_DEG,
    DR4B_HEIGHT_1_DEG,
    DR4B_HEIGHT_2_DEG,
    DR4B_HEIGHT_3_DEG,
    DR4B_HEIGHT_4_DEG
};

const char *const DR4B_PRESET_MOVING_LABELS[DR4B_NUM_PRESETS] = {
    "DR4B: -> ZERO",
    "DR4B: -> H1 150",
    "DR4B: -> H2 300",
    "DR4B: -> H3 450",
    "DR4B: -> H4 600"
};

const char *const DR4B_PRESET_DONE_LABELS[DR4B_NUM_PRESETS] = {
    "DR4B: 0 (ZERO)",
    "DR4B: H1 (150d)",
    "DR4B: H2 (300d)",
    "DR4B: H3 (450d)",
    "DR4B: H4 (600d)"
};

// ---- Startup auto-homing settings ----
const double DR4B_HOMING_SPEED_PERCENT  = 25.0; // Gentle downward speed to find bottom stop
const int    DR4B_HOMING_TORQUE_PERCENT = 35;   // Low torque during homing to protect gears
const int    DR4B_HOMING_TIMEOUT_MS     = 3000; // Max time allowed for startup homing

// ---- DR4B tuning ----
const double    DR4B_KP                        = 0.45;
const double    DR4B_SYNC_KP                   = 0.20;
const double    DR4B_MIN_SPEED_PERCENT         = 10.0;
const double    DR4B_MAX_SPEED_PERCENT         = 75.0;
const double    DR4B_MANUAL_UP_SPEED_PERCENT   = 75.0;
const double    DR4B_MANUAL_DOWN_SPEED_PERCENT = 50.0;
const double    DR4B_TARGET_TOLERANCE_DEG      = 5.0;
const brakeType DR4B_STOP_MODE                 = hold;

/* =================== END ADJUSTABLE SETTINGS =================== */

// =====================================================================
// Claw logic
// =====================================================================

class TwoPositionToggle {
    double firstTarget;
    double secondTarget;
    bool atFirst;

public:
    TwoPositionToggle(double first, double second, bool startsAtFirst)
        : firstTarget(first), secondTarget(second), atFirst(startsAtFirst) {}

    bool isAtFirst() const { return atFirst; }
    double nextTarget() const { return atFirst ? secondTarget : firstTarget; }
    void markMoveSucceeded() { atFirst = !atFirst; }
    void resetToFirst() { atFirst = true; }
};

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

// motor    ClawMotor     = motor(CLAW_MOTOR_PORT,     CLAW_MOTOR_REVERSED);
// rotation ClawSensor    = rotation(CLAW_SENSOR_PORT, CLAW_SENSOR_REVERSED);
// motor    RotationMotor = motor(ROTATION_MOTOR_PORT, ROTATION_MOTOR_REVERSED);

// TwoPositionToggle clawState(CLAW_OPEN_TARGET_DEG,
//                             CLAW_MAX_CLOSE_DEG,
//                             CLAW_STARTS_OPEN);

// TwoPositionToggle rotationState(ROTATION_HOME_TARGET_DEG,
//                                 ROTATION_TURNED_TARGET_DEG,
//                                 ROTATION_STARTS_HOME);

// volatile bool clawIsMoving     = false;
// volatile bool rotationIsMoving = false;

enum class MoveResult {
    reachedTarget,
    timedOut,
    deviceDisconnected,
    cancelled
};

void showControllerLine(int row, const char *message) {
    Controller1.Screen.clearLine(row);
    Controller1.Screen.setCursor(row, 1);
    Controller1.Screen.print(message);
}

MoveResult moveUsingSensor(motor      &mechanismMotor,
                           rotation   &mechanismSensor,
                           double      targetDegrees,
                           double      proportionalGain,
                           double      minimumSpeedPercent,
                           double      maximumSpeedPercent,
                           brakeType   reachedStopMode,
                           bool        stallCountsAsReached) {
    const double startTimeMs = Brain.Timer.time(msec);

    double lastPos        = mechanismSensor.position(degrees);
    double lastPosCheckMs = startTimeMs;

    while (true) {
        if (!mechanismMotor.installed() || !mechanismSensor.installed()) {
            mechanismMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double currentPos   = mechanismSensor.position(degrees);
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

/*
double getClawPositionDeg() {
    return ClawMotor.position(degrees);
}

// Adaptive claw close: spins forward until jaws wrap around any object (or hit physical stop),
// then locks position with safe continuous holding torque so it grips any object size.
MoveResult closeClawOnAnyObject() {
    if (!ClawMotor.installed()) {
        ClawMotor.stop(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    const double startTimeMs = Brain.Timer.time(msec);
    const double startPos    = ClawMotor.position(degrees);
    double lastPos           = startPos;
    double lastPosCheckMs    = startTimeMs + CLAW_SPINUP_GRACE_MS;

    ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    ClawMotor.spin(forward, CLAW_CLOSE_SPEED_PERCENT, percent);

    while (true) {
        if (!Competition.isEnabled()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = ClawMotor.position(degrees);
        const double traveled   = currentPos - startPos;

        // Reached max close travel limit
        if ((traveled < 0.0 ? -traveled : traveled) >= CLAW_MAX_CLOSE_DEG) {
            ClawMotor.setMaxTorque(CLAW_HOLD_TORQUE_PERCENT, percent);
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
                // Jaws wrapped around object (or reached closed stop)! Lock with holding torque.
                ClawMotor.setMaxTorque(CLAW_HOLD_TORQUE_PERCENT, percent);
                ClawMotor.stop(TARGET_STOP_MODE);
                return MoveResult::reachedTarget;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            ClawMotor.setMaxTorque(CLAW_HOLD_TORQUE_PERCENT, percent);
            ClawMotor.stop(TARGET_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Adaptive claw open: spins reverse until back at open zero point (or physical open stop),
// then re-zeros the open position so every subsequent grip starts from a clean 0.0 deg.
MoveResult openClawAdaptive() {
    if (!ClawMotor.installed()) {
        ClawMotor.stop(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    const double startTimeMs  = Brain.Timer.time(msec);
    const double startPos     = ClawMotor.position(degrees);
    const bool   hadForwardTravel = (startPos > 15.0);
    double lastPos            = startPos;
    double lastPosCheckMs     = startTimeMs + CLAW_SPINUP_GRACE_MS;

    ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    ClawMotor.spin(reverse, CLAW_MAX_SPEED_PERCENT, percent);

    while (true) {
        if (!Competition.isEnabled()) {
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
                // Reached physical open stop; re-zero encoders here
                ClawMotor.stop(TARGET_STOP_MODE);
                ClawMotor.setPosition(0.0, degrees);
                if (ClawSensor.installed()) {
                    ClawSensor.setPosition(0.0, degrees);
                }
                return MoveResult::reachedTarget;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            ClawMotor.stop(TARGET_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

void toggleClaw() {
    if (!canRunDriverControl() || clawIsMoving) return;
    clawIsMoving = true;

    const bool movingToClosed = clawState.isAtFirst();
    showControllerLine(2, movingToClosed ? "Claw: GRIPPING..." : "Claw: OPENING...");

    MoveResult result;
    if (movingToClosed) {
        result = closeClawOnAnyObject();
    } else {
        result = openClawAdaptive();
    }

    if (result == MoveResult::reachedTarget) {
        clawState.markMoveSucceeded();
        if (clawState.isAtFirst()) {
            showControllerLine(2, "Claw: OPEN (0d)");
        } else {
            Controller1.Screen.clearLine(2);
            Controller1.Screen.setCursor(2, 1);
            Controller1.Screen.print("Claw: GRIP @ %.0fd", getClawPositionDeg());
        }
    } else if (result == MoveResult::cancelled) {
        // Field disabled mid-move; exit cleanly without rumbling
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(2, "Claw: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(2, "Claw: TIMEOUT");
        Controller1.rumble("--");
    }

    clawIsMoving = false;
}
*/

/*
void toggleRotation() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving = true;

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

    rotationIsMoving = false;
}

void rotateToHome() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving = true;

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

    rotationIsMoving = false;
}
*/

// =====================================================================
// DR4B lift logic
// =====================================================================

motor Dr4bLeftMotor  = motor(DR4B_LEFT_MOTOR_PORT,  gearSetting::ratio18_1, DR4B_LEFT_MOTOR_REVERSED);
motor Dr4bRightMotor = motor(DR4B_RIGHT_MOTOR_PORT, gearSetting::ratio18_1, DR4B_RIGHT_MOTOR_REVERSED);

volatile bool dr4bIsMoving    = false;
bool          dr4bHomed       = false;
int           dr4bPresetIndex = 0; // 0 = Bottom (0 deg), 1..4 = Heights 1..4

bool dr4bDevicesInstalled() {
    return Dr4bLeftMotor.installed() && Dr4bRightMotor.installed();
}

double getDr4bPositionDeg() {
    return (Dr4bLeftMotor.position(degrees) + Dr4bRightMotor.position(degrees)) / 2.0;
}

void stopDr4b(brakeType mode) {
    Dr4bLeftMotor.stop(mode);
    Dr4bRightMotor.stop(mode);
}

double clampPercent(double value, double minVal, double maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

void spinDr4bSynced(directionType dir, double speedPercent) {
    const double diff = Dr4bLeftMotor.position(degrees) - Dr4bRightMotor.position(degrees);
    const double sign = (dir == forward) ? 1.0 : -1.0;
    const double syncOffset = sign * diff * DR4B_SYNC_KP;

    const double leftSpeed  = clampPercent(speedPercent - syncOffset, 0.0, 100.0);
    const double rightSpeed = clampPercent(speedPercent + syncOffset, 0.0, 100.0);

    Dr4bLeftMotor.spin(dir, leftSpeed, percent);
    Dr4bRightMotor.spin(dir, rightSpeed, percent);
}

// Automatically lowers the DR4B to its bottom physical stop once Driver Control is enabled
// and sets 0.0 deg there. Never call in pre_auton() (motors are disabled before match start).
void homeDr4bAtStartup() {
    if (!canRunDriverControl() || !dr4bDevicesInstalled()) {
        return;
    }

    dr4bIsMoving = true;
    showControllerLine(1, "DR4B: HOMING 0...");

    Dr4bLeftMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);

    const double startTimeMs = Brain.Timer.time(msec);
    double lastPos           = getDr4bPositionDeg();
    double lastPosCheckMs    = startTimeMs;
    bool   homingCancelled   = false;

    Dr4bLeftMotor.spin(reverse, DR4B_HOMING_SPEED_PERCENT, percent);
    Dr4bRightMotor.spin(reverse, DR4B_HOMING_SPEED_PERCENT, percent);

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

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = getDr4bPositionDeg();

        if (nowMs - startTimeMs >= 100 && nowMs - lastPosCheckMs >= STALL_TIME_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                // Reached physical bottom hard stop
                break;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= DR4B_HOMING_TIMEOUT_MS) {
            break;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    if (!homingCancelled) {
        // Briefly relax gears against bottom stop, then zero both encoders and restore full hold torque
        stopDr4b(coast);
        wait(80, msec);
        Dr4bLeftMotor.setPosition(0.0, degrees);
        Dr4bRightMotor.setPosition(0.0, degrees);
        dr4bPresetIndex = 0;
        dr4bHomed       = true;
    }

    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    stopDr4b(DR4B_STOP_MODE);

    dr4bIsMoving = false;
}

MoveResult moveDr4bToTarget(double targetDegrees) {
    const double startTimeMs = Brain.Timer.time(msec);

    double lastPos        = getDr4bPositionDeg();
    double lastPosCheckMs = startTimeMs;

    while (true) {
        if (!Competition.isEnabled()) {
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        if (!dr4bDevicesInstalled()) {
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        if (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()) {
            return MoveResult::cancelled;
        }

        const double currentPos   = getDr4bPositionDeg();
        const double errorDegrees = targetDegrees - currentPos;

        if ((errorDegrees < 0.0 ? -errorDegrees : errorDegrees) <= DR4B_TARGET_TOLERANCE_DEG) {
            stopDr4b(DR4B_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        const double nowMs = Brain.Timer.time(msec);
        if (nowMs - lastPosCheckMs >= STALL_TIME_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                stopDr4b(DR4B_STOP_MODE);
                return MoveResult::timedOut;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::timedOut;
        }

        const double speedPercent =
            clampedControlPercent(errorDegrees,
                                  DR4B_KP,
                                  DR4B_MIN_SPEED_PERCENT,
                                  DR4B_MAX_SPEED_PERCENT);

        spinDr4bSynced(errorDegrees > 0.0 ? forward : reverse, speedPercent);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

void moveDr4bToPresetIndex(int index) {
    if (!canRunDriverControl()) return;
    if (index < 0) index = 0;
    if (index >= DR4B_NUM_PRESETS) index = DR4B_NUM_PRESETS - 1;

    if (dr4bIsMoving || DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()) {
        return;
    }
    dr4bIsMoving    = true;
    dr4bPresetIndex = index;

    showControllerLine(1, DR4B_PRESET_MOVING_LABELS[index]);
    const MoveResult result = moveDr4bToTarget(DR4B_PRESET_TARGETS[index]);

    if (result == MoveResult::reachedTarget) {
        showControllerLine(1, DR4B_PRESET_DONE_LABELS[index]);
    } else if (result == MoveResult::cancelled) {
        if (canRunDriverControl()) {
            showControllerLine(1, "DR4B: MANUAL");
        }
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(1, "DR4B: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(1, "DR4B: TIMEOUT");
        Controller1.rumble("--");
    }

    dr4bIsMoving = false;
}

// L1: Step up through the 4 heights (0 -> H1 -> H2 -> H3 -> H4)
void stepDr4bHeightUp() {
    if (!canRunDriverControl()) return;
    int nextIndex = dr4bPresetIndex + 1;
    if (nextIndex >= DR4B_NUM_PRESETS) {
        nextIndex = DR4B_NUM_PRESETS - 1;
    }
    moveDr4bToPresetIndex(nextIndex);
}

// L2: Step down through the heights back to zero (H4 -> H3 -> H2 -> H1 -> 0)
void stepDr4bHeightDown() {
    if (!canRunDriverControl()) return;
    int prevIndex = dr4bPresetIndex - 1;
    if (prevIndex < 0) {
        prevIndex = 0;
    }
    moveDr4bToPresetIndex(prevIndex);
}

// Button A: Cycle through the 4 varying heights above zero (H1 -> H2 -> H3 -> H4 -> H1)
void cycleDr4bFourHeights() {
    if (!canRunDriverControl()) return;
    int nextHeight = dr4bPresetIndex + 1;
    if (nextHeight < 1 || nextHeight >= DR4B_NUM_PRESETS) {
        nextHeight = 1;
    }
    moveDr4bToPresetIndex(nextHeight);
}

// =====================================================================
// Brain Screen Dashboard: Team 43093 WARRIOR BOTS (Blue & White Theme)
// =====================================================================

void drawBrainArtBackdrop() {
    // Deep navy blue background
    Brain.Screen.clearScreen("#0A1E46");

    // Outer crisp white frame
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#0A1E46");
    Brain.Screen.drawRectangle(4, 4, 472, 232);

    // Top Royal Blue Header Banner
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#1D4ED8");
    Brain.Screen.drawRectangle(4, 4, 472, 42);

    // White team number badge inside top-left header
    Brain.Screen.setPenWidth(1);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#FFFFFF");
    Brain.Screen.drawRectangle(10, 10, 108, 30);

    Brain.Screen.setFont(fontType::mono30);
    Brain.Screen.setPenColor("#1D4ED8");
    Brain.Screen.printAt(18, 34, false, "43093");

    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(135, 34, false, "WARRIOR BOTS");
    Brain.Screen.setFont(fontType::mono20);

    // Left Telemetry Card (Blue & White)
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.drawRectangle(10, 54, 245, 174);

    // Left Card Header Strip
    Brain.Screen.setPenWidth(1);
    Brain.Screen.setFillColor("#1D4ED8");
    Brain.Screen.drawRectangle(10, 54, 245, 24);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(20, 72, false, "SUBSYSTEM TELEMETRY");

    // Right Team & Status Card (Blue & White)
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.drawRectangle(263, 54, 207, 174);

    // Right Card Header Strip
    Brain.Screen.setPenWidth(1);
    Brain.Screen.setFillColor("#1D4ED8");
    Brain.Screen.drawRectangle(263, 54, 207, 24);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(275, 72, false, "TEAM 43093 STATUS");

    // Team Banner Box inside Right Card
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#1D4ED8");
    Brain.Screen.drawRectangle(275, 88, 183, 58);

    Brain.Screen.setFont(fontType::mono30);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(318, 115, false, "43093");
    Brain.Screen.setFont(fontType::mono20);
    Brain.Screen.printAt(294, 138, false, "WARRIOR BOTS");
}

void showBrainTelemetry() {
    // const double clawDeg = getClawPositionDeg();
    // const double turnDeg = RotationMotor.position(degrees);
    const double dr4bAvg = getDr4bPositionDeg();
    const double dr4bL   = Dr4bLeftMotor.position(degrees);
    const double dr4bR   = Dr4bRightMotor.position(degrees);

    // --- Left Card: Live Subsystem Readouts ---
    Brain.Screen.setFont(fontType::mono20);
    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    // Brain.Screen.printAt(18, 102, true, "CLAW : %6.1f deg [%s]",
    //                      clawDeg, clawState.isAtFirst() ? "OPEN" : "GRIP");
    // Brain.Screen.printAt(18, 130, true, "WRIST: %6.1f deg       ",
    //                      turnDeg);
    Brain.Screen.printAt(18, 158, true, "DR4B : %6.1f deg [H%d]  ",
                         dr4bAvg, dr4bPresetIndex);
    Brain.Screen.printAt(18, 186, true, "L / R: %5.0f / %5.0f deg",
                         dr4bL, dr4bR);
    // Brain.Screen.printAt(18, 214, true, "SENSOR P6: %5.1f deg   ",
    //                      ClawSensor.installed() ? ClawSensor.position(degrees) : 0.0);

    // --- Right Card: Speed, Match State & Lift Status ---
    const char *modeLabel = "MODE: DISABLED    ";
    if (Competition.isEnabled()) {
        modeLabel = Competition.isAutonomous() ? "MODE: AUTONOMOUS  " : "MODE: DRIVER CTRL ";
    }

    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(275, 166, true, "%s", modeLabel);

    // Blue & White Speed Bar Meter (x: 275..458, y: 174..190)
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#0A1E46");
    Brain.Screen.drawRectangle(275, 174, 183, 16);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#FFFFFF");
    Brain.Screen.drawRectangle(278, 177, speedLevel * 17, 10);

    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(275, 214, true, "SPD:%3d%% %-9s",
                         speedLevel * 10, DR4B_PRESET_DONE_LABELS[dr4bPresetIndex]);
}

bool allDevicesInstalled() {
    return // ClawMotor.installed() &&
           // RotationMotor.installed() &&
           dr4bDevicesInstalled();
}

void showMissingDevices() {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 25,  "DEVICE ERROR - check ports:");
    // Brain.Screen.printAt(10, 55,  false, "P8  claw motor:  %s",
    //                      ClawMotor.installed()      ? "OK" : "MISSING");
    // Brain.Screen.printAt(10, 80,  false, "P6  claw sensor: %s",
    //                      ClawSensor.installed()     ? "OK" : "MISSING");
    // Brain.Screen.printAt(10, 105, false, "P7  turn motor:  %s",
    //                      RotationMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 130, false, "P16 DR4B left:   %s",
                         Dr4bLeftMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 155, false, "P6  DR4B right:  %s",
                         Dr4bRightMotor.installed() ? "OK" : "MISSING");

    Controller1.Screen.clearScreen();
    showControllerLine(1, "DEVICE ERROR");
    showControllerLine(2, "Check P16/6 DR4B");
    Controller1.rumble("---");
}

/* ========================================================================== */
/* ===================== COMPETITION TEMPLATE =============================== */
/* ========================================================================== */

bool devicesReadyOnBoot = false;

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  Runs once when the robot turns on (while DISABLED on a field switch).    */
/*  VEX V5RC Rule: Do NOT command motor movement here — only configure       */
/*  devices, zero sensors/encoders, and draw the Brain screen.               */
/*---------------------------------------------------------------------------*/
void pre_auton(void) {
    // 1. Configure Drivetrain
    configureDriveMotor(leftAxle2);
    configureDriveMotor(leftAxle3);
    configureDriveMotor(rightAxle2);
    configureDriveMotor(rightAxle3);

    // 2. Configure Claw, Rotation, and DR4B Lift
    // ClawMotor.setStopping(TARGET_STOP_MODE);
    // RotationMotor.setStopping(brake);
    Dr4bLeftMotor.setStopping(DR4B_STOP_MODE);
    Dr4bRightMotor.setStopping(DR4B_STOP_MODE);
    // ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    // RotationMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);

    // 3. Verify connected devices and zero encoders (no motor motion while disabled)
    if (!allDevicesInstalled()) {
        devicesReadyOnBoot = false;
        showMissingDevices();
    } else {
        devicesReadyOnBoot = true;
        // ClawMotor.setPosition(
        //     initialSensorPosition(CLAW_OPEN_TARGET_DEG,
        //                           CLAW_MAX_CLOSE_DEG,
        //                           CLAW_STARTS_OPEN),
        //     degrees);
        // if (ClawSensor.installed()) {
        //     ClawSensor.setPosition(
        //         initialSensorPosition(CLAW_OPEN_TARGET_DEG,
        //                               CLAW_MAX_CLOSE_DEG,
        //                               CLAW_STARTS_OPEN),
        //         degrees);
        // }
        // RotationMotor.setPosition(
        //     initialSensorPosition(ROTATION_HOME_TARGET_DEG,
        //                           ROTATION_TURNED_TARGET_DEG,
        //                           ROTATION_STARTS_HOME),
        //     degrees);
        Dr4bLeftMotor.setPosition(0.0, degrees);
        Dr4bRightMotor.setPosition(0.0, degrees);

        drawBrainArtBackdrop();
        showBrainTelemetry();
    }
}

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*                                                                           */
/*  Runs during the 15-second Autonomous period when enabled by Field        */
/*  Control. Driver controller inputs are disabled during this period.       */
/*---------------------------------------------------------------------------*/
void autonomous(void) {
    // clawIsMoving     = false;
    // rotationIsMoving = false;
    dr4bIsMoving     = false;

    // Place 15-second autonomous routine here when ready.
    // Example: driveSide(leftAxle2, leftAxle3, 50); driveSide(rightAxle2, rightAxle3, 50);
    //          wait(1000, msec);
    //          driveSide(leftAxle2, leftAxle3, 0); driveSide(rightAxle2, rightAxle3, 0);
}

/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*                                                                           */
/*  Runs during the 1:45 Driver Controlled period (and standalone practice). */
/*---------------------------------------------------------------------------*/
void usercontrol(void) {
    // Clear any movement locks left over if the robot was previously disabled mid-move
    // clawIsMoving     = false;
    // rotationIsMoving = false;
    dr4bIsMoving     = false;

    Controller1.Screen.clearScreen();

    // Auto-home DR4B to physical bottom once Driver Control is enabled
    // (Pressing R1 or R2 immediately cancels homing so driver always has priority)
    if (!dr4bHomed && dr4bDevicesInstalled()) {
        homeDr4bAtStartup();
    }

    showControllerLine(1, "L1/L2:H0-4 A:cycle");
    // showControllerLine(2, clawState.isAtFirst() ? "Claw: OPEN (0d)" : "Claw: GRIPPED");
    updateSpeedDisplay();

    // Master Driver Control Loop
    while (true) {
        // --- Drivetrain Logic with Speed Scaling ---
        double scaleFactor = speedLevel * 10.0 / 100.0;

        int leftSpeedRaw  = applyDeadband(Controller1.Axis3.value());
        int rightSpeedRaw = applyDeadband(Controller1.Axis2.value());

        int leftSpeed  = (int)(leftSpeedRaw * scaleFactor);
        int rightSpeed = (int)(rightSpeedRaw * scaleFactor);

        driveSide(leftAxle2, leftAxle3, leftSpeed);
        driveSide(rightAxle2, rightAxle3, rightSpeed);

        // --- Manual Rotation Logic ---
        // if (!rotationIsMoving) {
        //     if (Controller1.ButtonLeft.pressing()) {
        //         RotationMotor.spin(reverse, ROTATION_MANUAL_SPEED_PERCENT, percent);
        //     } else if (Controller1.ButtonRight.pressing()) {
        //         RotationMotor.spin(forward, ROTATION_MANUAL_SPEED_PERCENT, percent);
        //     } else {
        //         RotationMotor.stop(brake);
        //     }
        // }

        // --- Manual DR4B Lift Logic ---
        if (!dr4bIsMoving) {
            if (DR4B_UP_BUTTON.pressing() && getDr4bPositionDeg() < DR4B_MAX_LIMIT_DEG) {
                spinDr4bSynced(forward, DR4B_MANUAL_UP_SPEED_PERCENT);
            } else if (DR4B_DOWN_BUTTON.pressing()) {
                spinDr4bSynced(reverse, DR4B_MANUAL_DOWN_SPEED_PERCENT);
            } else {
                stopDr4b(DR4B_STOP_MODE);
            }
        }

        // Sleep 20 ms per official VEX Competition Template to prevent starving VEXos tasks
        wait(20, msec);
    }
}

/*---------------------------------------------------------------------------*/
/*                                   Main                                    */
/*---------------------------------------------------------------------------*/
int main() {
    // Set up callbacks for autonomous and driver control periods
    Competition.autonomous(autonomous);
    Competition.drivercontrol(usercontrol);

    // Run pre-autonomous setup once on boot (while disabled)
    pre_auton();

    // Bind driver control button callbacks once (all guarded by canRunDriverControl())
    // CLAW_TOGGLE_BUTTON.pressed(toggleClaw);
    // ROTATION_TOGGLE_BUTTON.pressed(toggleRotation);
    // ROTATION_HOME_BUTTON.pressed(rotateToHome);
    DR4B_STEP_UP_BUTTON.pressed(stepDr4bHeightUp);
    DR4B_STEP_DOWN_BUTTON.pressed(stepDr4bHeightDown);
    DR4B_CYCLE_HEIGHT_BUTTON.pressed(cycleDr4bFourHeights);
    Controller1.ButtonUp.pressed(increaseSpeed);
    Controller1.ButtonDown.pressed(decreaseSpeed);

    // Prevent main from exiting and keep Brain dashboard telemetry updated in every match phase
    double lastTelemetryMs = 0.0;
    while (true) {
        if (devicesReadyOnBoot) {
            const double nowMs = Brain.Timer.time(msec);
            if (nowMs - lastTelemetryMs >= TELEMETRY_UPDATE_MS) {
                showBrainTelemetry();
                lastTelemetryMs = nowMs;
            }
        }
        wait(100, msec);
    }

    return 0;
}