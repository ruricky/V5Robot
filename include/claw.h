#pragma once

#include "vex.h"
#include "robot_config.h"

extern TwoPositionToggle clawState;
extern TwoPositionToggle rotationState;

extern volatile bool clawIsMoving;
extern volatile bool rotationIsMoving;
extern double        currentRotationCmdPct;

// Active claw grip & thermal cooldown state
extern bool   clawActiveGripEnabled;
extern bool   clawInThermalCooldown;
extern bool   clawInPassiveHold;
extern bool   clawRecinching;
extern double clawTightestPosDeg;
extern double clawGripStartMs;
extern double clawRecinchStartMs;
extern double clawLastRecinchEndMs;

void       resetClawGripState();
double     getClawPositionDeg();
MoveResult engageFirmClawGrip();
MoveResult closeClawOnAnyObject();
void       maintainClawGrip();
MoveResult openClawAdaptive(bool forceFullOpen = false);
void       updateClawClosedDisplay();

void updateRotationSmoothOutput(double targetSignedPct, double dtSec);
void toggleRotation();
void rotateToHome();
