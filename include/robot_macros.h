#pragma once

#include "vex.h"
#include "robot_config.h"

enum class MacroAction {
    none,
    clawToggle,
    xxLiftAndBackOnly
    // barPush // Commented out (Macro A disabled)
};

extern volatile bool        autonActive;
extern volatile bool        clawNeedsFullOpen;
extern volatile bool        macroIsRunning;
extern volatile bool        driveIsMacroActive;
extern volatile bool        clawClosingInProgress;
extern volatile bool        xxUpgradeRequested;
extern volatile MacroAction pendingMacroAction;
extern double               lastClawXPressMs;
extern double               lastClawCloseStartMs;

bool isMacroAbortRequested();
bool isClawMoveCancelled();
void resetMacroState();

// Step-driven straight encoder drive controller (forward > 0, reverse < 0).
struct DriveMoveController {
    enum class Phase { driving, contactHold, braking, done };

    double     dirSign;
    double     targetDeg;
    double     speedPct;
    double     accelPctPerSec;
    int        timeoutMs;
    bool       enableContactHold;
    int        contactHoldMs;

    double     startLeftDeg;
    double     startRightDeg;
    double     startTimeMs;
    double     phaseStartMs;
    double     cmdMag;
    double     lastStallAvgDeg;
    double     lastStallCheckMs;
    Phase      phase;
    bool       timedOut;
    MoveResult result;

    void init(double distanceInches,
              double speed,
              double accelPps,
              int    timeout,
              bool   contactHold,
              int    holdMs);

    void cancel();
    bool step(double dtSec);
};

/* Commented out (only used by Macro A)
MoveResult driveMacroDistance(double distanceInches,
                              double speedPct,
                              double accelPctPerSec,
                              int    timeoutMs,
                              bool   enableContactHold,
                              int    contactHoldMs);
*/

void runXXPostCloseSequence();
void runClawToggleOrXX();
// void runBarPushMacro(); // Commented out (Macro A disabled)

void onClawXPressed();
// void onPushMacroAPressed(); // Commented out (Macro A disabled)
int  macroWorkerTask();
