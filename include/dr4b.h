#pragma once

#include "vex.h"
#include "robot_config.h"

extern volatile bool dr4bIsMoving;
extern bool          dr4bHomed;
extern bool          dr4bIsHolding;
extern double        currentDr4bCmdPct;

bool   dr4bDevicesInstalled();
double getDr4bPositionDeg();
void   stopDr4b(vex::brakeType mode);
void   spinDr4bSynced(vex::directionType dir, double speedPercent);
void   updateDr4bSmoothOutput(double targetSignedPct, double dtSec);
void   homeDr4bAtStartup();

// Step-driven DR4B position controller with upward gravity feedforward,
// breakaway speed floor, filtered D-term, and takeoff-only accel ramp.
struct Dr4bMoveController {
    double     targetDeg;
    double     maxUpPct;
    double     maxDownPct;
    double     toleranceDeg;
    int        settleMs;
    int        timeoutMs;
    bool       stopAtOrAbove;
    bool       autonMode;

    double     startTimeMs;
    double     prevPos;
    double     filteredVelDegSec;
    double     lastStallPos;
    double     lastStallCheckMs;
    double     integralTerm;
    double     cmdMagPct;
    int        prevErrorSign;
    int        settledMs;
    bool       done;
    MoveResult result;

    void init(double target,
              double maxUp,
              double maxDown,
              double tolDeg,
              int    settle,
              int    timeout,
              bool   oneWayUp,
              bool   isAuton = false);

    bool step(double dtSec);
};

MoveResult moveDr4bPrecision(double targetDegrees,
                             double maxUpPct,
                             double maxDownPct,
                             double toleranceDeg,
                             int    settleMs,
                             int    timeoutMs,
                             bool   isAuton = false);
