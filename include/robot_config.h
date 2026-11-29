#pragma once

#include "vex.h"
#include "robot_settings.h"

// Global VEX hardware & competition instances
extern vex::brain       Brain;
extern vex::controller  Controller1;
extern vex::competition Competition;

// Drivetrain motors
extern vex::motor leftAxle2;
extern vex::motor leftAxle3;
extern vex::motor rightAxle2;
extern vex::motor rightAxle3;

// Mechanism motors & sensors
extern vex::motor    ClawMotor;
extern vex::motor    RotationMotor;
extern vex::motor    Dr4bLeftMotor;
extern vex::motor    Dr4bRightMotor;
extern vex::inertial InertialSensor;

// Controller button mappings
extern const vex::controller::button &SPEED_UP_BUTTON;
extern const vex::controller::button &SPEED_DOWN_BUTTON;
extern const vex::controller::button &SPEED_FAST_BUTTON;
extern const vex::controller::button &SPEED_SLOW_BUTTON;

extern const vex::controller::button &CLAW_TOGGLE_BUTTON;
extern const vex::controller::button &ROTATION_TOGGLE_BUTTON;
extern const vex::controller::button &ROTATION_HOME_BUTTON;
extern const vex::controller::button &ROTATION_LEFT_BUTTON;
extern const vex::controller::button &ROTATION_RIGHT_BUTTON;

extern const vex::controller::button &DR4B_UP_BUTTON;
extern const vex::controller::button &DR4B_DOWN_BUTTON;

extern const vex::controller::button &DRIVE_REVERSE_BUTTON;
// extern const vex::controller::button &MACRO_PUSH_BUTTON; // Commented out (Macro A disabled)

extern bool devicesReadyOnBoot;

// Competition mode checks
bool canRunDriverControl();
bool canRunAutonomous();

// Shared helper types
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
    void setAtFirst(bool val) { atFirst = val; }
};

enum class MoveResult {
    reachedTarget,
    timedOut,
    deviceDisconnected,
    cancelled
};

// Shared math, display, and motor utilities
double slewToward(double current, double target, double maxStep);
double clampPercent(double value, double minVal, double maxVal);
double initialSensorPosition(double firstTarget, double secondTarget, bool startsAtFirst);
double clampedControlPercent(double error, double gain, double minSpeed, double maxSpeed);
void   showControllerLine(int row, const char *message);

MoveResult moveUsingMotorEncoder(vex::motor    &mechanismMotor,
                                 double         targetDegrees,
                                 double         proportionalGain,
                                 double         minimumSpeedPercent,
                                 double         maximumSpeedPercent,
                                 vex::brakeType reachedStopMode,
                                 bool           stallCountsAsReached);

bool allDevicesInstalled();
void showMissingDevices();
