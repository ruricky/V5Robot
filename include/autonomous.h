#pragma once

#include "vex.h"
#include "robot_settings.h"
#include "robot_config.h"

extern bool   imuCalibrated;
extern double autonTrackedHeadingDeg;
extern double autonLastDriveRemainingCm;

bool   imuAvailable();
double getImuRotationDeg();
double driveCmToMotorDeg(double cm);
double getAutonDisplacementCm();

void autonWait(int ms);
void autonBegin(bool startsPreloaded = true, double startDr4bDeg = 0.0);

MoveResult autonClawClose();
MoveResult autonClawOpen();
void       autonEnsureClawGrip();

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
                        double maxSpeedPct  = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs    = AUTON_DRIVE_TIMEOUT_MS,
                        double toleranceDeg = AUTON_DRIVE_TOLERANCE_DEG);

MoveResult autonDriveIn(double distanceInches,
                        double maxSpeedPct  = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs    = AUTON_DRIVE_TIMEOUT_MS,
                        double toleranceDeg = AUTON_DRIVE_TOLERANCE_DEG);

MoveResult autonReturnToStartLine(double targetOffsetCm = 0.0,
                                  double maxSpeedPct    = AUTON_REALIGN_DRIVE_SPEED_PCT,
                                  int    timeoutMs      = AUTON_DRIVE_TIMEOUT_MS);

MoveResult autonTurnTo(double targetHeadingDeg,
                       double maxSpeedPct  = AUTON_TURN_DEFAULT_SPEED,
                       int    timeoutMs    = AUTON_TURN_TIMEOUT_MS,
                       double toleranceDeg = AUTON_TURN_TOLERANCE_DEG);

MoveResult autonTurn(double deltaDeg,
                     double maxSpeedPct  = AUTON_TURN_DEFAULT_SPEED,
                     int    timeoutMs    = AUTON_TURN_TIMEOUT_MS,
                     double toleranceDeg = AUTON_TURN_TOLERANCE_DEG);

bool autonDriveAndLiftCm(double distanceCm,
                         double liftTargetDeg,
                         double liftStartAfterCm = 0.0,
                         double driveSpeedPct    = AUTON_DRIVE_DEFAULT_SPEED,
                         int    timeoutMs        = AUTON_DRIVE_TIMEOUT_MS);

void autonomous(void);
