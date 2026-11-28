#pragma once

#include "vex.h"

struct MotorThermalEntry {
    const char *label;
    vex::motor *dev;
};

struct ThermalSnapshot {
    double      hottestTempC;
    const char *hottestLabel;
    int         warnCount;
    int         alertLevel; // 0 = OK, 1 = WARM (>= 48C), 2 = HOT (>= 54C)
};

extern int         currentThermalAlertLevel;
extern int         lastBrainBannerLevel;
extern const char *lastBrainBannerLabel;
extern int         lastBrainBannerTempInt;
extern int         lastCtrlAlertLevel;
extern const char *lastCtrlAlertLabel;
extern int         lastCtrlAlertTempInt;
extern double      lastOverheatRumbleMs;

ThermalSnapshot scanAllMotorTemps();
void            drawNormalBrainHeader();
void            updateThermalAlerts(const ThermalSnapshot &snap);
void            drawBrainArtBackdrop();
void            showBrainTelemetry();
