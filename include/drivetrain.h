#pragma once

#include "vex.h"

extern int    speedLevel;
extern int    driveSpeedPercent;
extern double currentLeftDrivePct;
extern double currentRightDrivePct;

double getAntiTipHeightRatio(double liftDeg);
double getAntiTipDriveMultiplier(double liftDeg);
double getAntiTipDriveSlewRate(double liftDeg);

int    applyDeadband(int value);
void   configureDriveMotor(vex::motor &m);
void   driveSide(vex::motor &motorA, vex::motor &motorB, double speed);
double getDriveSidePositionDeg(vex::motor &m1, vex::motor &m2);
double driveInchesToMotorDeg(double inches);
void   stopAllDriveMotors(vex::brakeType mode);
void   restoreDriveCoastMode();

void updateSpeedDisplay();
void increaseSpeed();
void decreaseSpeed();
void setDriveSpeedFast();
void setDriveSpeedSlow();
