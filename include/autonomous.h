#pragma once

#include "vex.h"
#include "robot_settings.h"
#include "robot_config.h"

extern bool   imuCalibrated;
extern double autonTrackedHeadingDeg;

bool   imuAvailable();
double getImuRotationDeg();
double driveCmToMotorDeg(double cm);

void autonWait(int ms);
void autonBegin(bool startsPreloaded = true, double startDr4bDeg = 0.0);

MoveResult autonClawClose();
MoveResult autonClawOpen();

MoveResult autonLiftTo(double targetDeg,
                       double maxUpPct   = AUTON_LIFT_UP_SPEED_PCT,
                       double maxDownPct = AUTON_LIFT_DOWN_SPEED_PCT,
                       int    timeoutMs  = AUTON_LIFT_TIMEOUT_MS);

MoveResult autonLiftBy(double deltaDeg,
                       double maxUpPct   = AUTON_LIFT_UP_SPEED_PCT,
                       double maxDownPct = AUTON_LIFT_DOWN_SPEED_PCT,
                       int    timeoutMs  = AUTON_LIFT_TIMEOUT_MS);

MoveResult autonWristTo(double targetDeg);

MoveResult autonDriveCm(double distanceCm,
                        double maxSpeedPct = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs   = AUTON_DRIVE_TIMEOUT_MS);

MoveResult autonDriveIn(double distanceInches,
                        double maxSpeedPct = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs   = AUTON_DRIVE_TIMEOUT_MS);

MoveResult autonTurnTo(double targetHeadingDeg,
                       double maxSpeedPct = AUTON_TURN_DEFAULT_SPEED,
                       int    timeoutMs   = AUTON_TURN_TIMEOUT_MS);

MoveResult autonTurn(double deltaDeg,
                     double maxSpeedPct = AUTON_TURN_DEFAULT_SPEED,
                     int    timeoutMs   = AUTON_TURN_TIMEOUT_MS);

void autonDriveAndLiftCm(double distanceCm,
                         double liftTargetDeg,
                         double liftStartAfterCm = 0.0,
                         double driveSpeedPct    = AUTON_DRIVE_DEFAULT_SPEED,
                         int    timeoutMs        = AUTON_DRIVE_TIMEOUT_MS);

void autonomous(void);
