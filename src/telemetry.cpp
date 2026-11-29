#include "telemetry.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "drivetrain.h"
#include "claw.h"
#include "dr4b.h"
#include "robot_macros.h"

using namespace vex;

int         currentThermalAlertLevel = 0;
int         lastBrainBannerLevel     = -1;
const char *lastBrainBannerLabel     = "";
int         lastBrainBannerTempInt   = -1;
int         lastCtrlAlertLevel       = 0;
const char *lastCtrlAlertLabel       = "";
int         lastCtrlAlertTempInt     = -1;
double      lastOverheatRumbleMs     = 0.0;

ThermalSnapshot scanAllMotorTemps() {
    MotorThermalEntry motors[] = {
        {"DRV-L2", &leftAxle2},
        {"DRV-L3", &leftAxle3},
        {"DRV-R2", &rightAxle2},
        {"DRV-R3", &rightAxle3},
        {"DR4B-L", &Dr4bLeftMotor},
        {"DR4B-R", &Dr4bRightMotor},
        {"CLAW",   &ClawMotor},
        {"WRIST",  &RotationMotor}
    };
    const int numMotors = static_cast<int>(sizeof(motors) / sizeof(motors[0]));

    ThermalSnapshot snap;
    snap.hottestTempC = 0.0;
    snap.hottestLabel = "NONE";
    snap.warnCount    = 0;
    snap.alertLevel   = 0;

    for (int i = 0; i < numMotors; i++) {
        if (!motors[i].dev->installed()) continue;
        const double tempC = motors[i].dev->temperature(temperatureUnits::celsius);
        if (tempC >= MOTOR_TEMP_WARN_C) {
            snap.warnCount++;
        }
        if (tempC > snap.hottestTempC) {
            snap.hottestTempC = tempC;
            snap.hottestLabel = motors[i].label;
        }
    }

    // Apply hysteresis so warnings don't flicker at threshold boundaries
    if (snap.hottestTempC >= MOTOR_TEMP_HOT_C) {
        currentThermalAlertLevel = 2;
    } else if (currentThermalAlertLevel == 2 && snap.hottestTempC >= MOTOR_TEMP_HOT_C - 3.0) {
        currentThermalAlertLevel = 2;
    } else if (snap.hottestTempC >= MOTOR_TEMP_WARN_C) {
        currentThermalAlertLevel = 1;
    } else if (currentThermalAlertLevel >= 1 && snap.hottestTempC >= MOTOR_TEMP_CLEAR_C) {
        currentThermalAlertLevel = 1;
    } else {
        currentThermalAlertLevel = 0;
    }

    snap.alertLevel = currentThermalAlertLevel;
    return snap;
}

void drawNormalBrainHeader() {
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
}

void updateThermalAlerts(const ThermalSnapshot &snap) {
    const int tempInt = static_cast<int>(snap.hottestTempC + 0.5);

    // 1. Brain Screen Top Banner (turns bright Amber on WARM or bright Red on OVERHEAT)
    if (snap.alertLevel != lastBrainBannerLevel ||
        (snap.alertLevel > 0 &&
         (snap.hottestLabel != lastBrainBannerLabel || tempInt != lastBrainBannerTempInt))) {
        if (snap.alertLevel == 0) {
            drawNormalBrainHeader();
        } else {
            const char *bgColor = (snap.alertLevel == 2) ? "#DC2626" : "#D97706";
            Brain.Screen.setPenWidth(2);
            Brain.Screen.setPenColor("#FFFFFF");
            Brain.Screen.setFillColor(bgColor);
            Brain.Screen.drawRectangle(4, 4, 472, 42);

            Brain.Screen.setFont(fontType::mono30);
            Brain.Screen.setPenColor("#FFFFFF");
            if (snap.alertLevel == 2) {
                if (snap.warnCount > 1) {
                    Brain.Screen.printAt(14, 34, false, "!HOT %s %dC (+%d)!",
                                         snap.hottestLabel, tempInt, snap.warnCount - 1);
                } else {
                    Brain.Screen.printAt(14, 34, false, "!OVERHEAT: %s %dC!",
                                         snap.hottestLabel, tempInt);
                }
            } else {
                Brain.Screen.printAt(14, 34, false, "WARM MOTOR: %s %dC",
                                     snap.hottestLabel, tempInt);
            }
            Brain.Screen.setFont(fontType::mono20);
        }

        lastBrainBannerLevel   = snap.alertLevel;
        lastBrainBannerLabel   = snap.hottestLabel;
        lastBrainBannerTempInt = tempInt;
    }

    // 2. Controller Screen Line 1 + Haptic Rumble (only during active Driver Control)
    if (!canRunDriverControl() || dr4bIsMoving || macroIsRunning) {
        return;
    }

    const double nowMs = Brain.Timer.time(msec);
    if (snap.alertLevel > 0) {
        const bool escalated   = (snap.alertLevel > lastCtrlAlertLevel);
        const bool textChanged = (snap.alertLevel != lastCtrlAlertLevel) ||
                                 (snap.hottestLabel != lastCtrlAlertLabel) ||
                                 (tempInt != lastCtrlAlertTempInt);
        if (textChanged) {
            Controller1.Screen.clearLine(1);
            Controller1.Screen.setCursor(1, 1);
            if (snap.alertLevel == 2) {
                Controller1.Screen.print("!HOT %s %dC!", snap.hottestLabel, tempInt);
            } else {
                Controller1.Screen.print("WARM %s %dC", snap.hottestLabel, tempInt);
            }
            lastCtrlAlertLevel   = snap.alertLevel;
            lastCtrlAlertLabel   = snap.hottestLabel;
            lastCtrlAlertTempInt = tempInt;
        }

        if (escalated) {
            Controller1.rumble((snap.alertLevel == 2) ? "---" : "-.");
            lastOverheatRumbleMs = nowMs;
        } else if (snap.alertLevel == 2 &&
                   (nowMs - lastOverheatRumbleMs) >= MOTOR_OVERHEAT_RUMBLE_MS) {
            Controller1.rumble("--");
            lastOverheatRumbleMs = nowMs;
        }
    } else if (lastCtrlAlertLevel > 0) {
        showControllerLine(1, "DR4B: READY");
        lastCtrlAlertLevel   = 0;
        lastCtrlAlertLabel   = "";
        lastCtrlAlertTempInt = -1;
    }
}

void drawBrainArtBackdrop() {
    // Deep navy blue background
    Brain.Screen.clearScreen("#0A1E46");

    // Outer crisp white frame
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#0A1E46");
    Brain.Screen.drawRectangle(4, 4, 472, 232);

    // Top Header Banner (switches to Amber/Red automatically if any motor overheats)
    drawNormalBrainHeader();
    lastBrainBannerLevel = 0;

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
    Brain.Screen.printAt(272, 72, false, "BUILD: %s", __TIME__);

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
    const double clawDeg = getClawPositionDeg();
    const double turnDeg = RotationMotor.position(degrees);
    const double dr4bAvg = getDr4bPositionDeg();
    const double dr4bL   = getDr4bLeftDeg();
    const double dr4bR   = getDr4bRightDeg();

    const ThermalSnapshot thermal = scanAllMotorTemps();
    updateThermalAlerts(thermal);

    const char *clawLabel = clawState.isAtFirst()
                                ? "OPEN"
                                : (clawInThermalCooldown
                                       ? "COOL"
                                       : ((clawNeedsFullOpen && !clawActiveGripEnabled) ? "PREL" : "GRIP"));

    // --- Left Card: Live Subsystem Readouts ---
    Brain.Screen.setFont(fontType::mono20);
    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(18, 102, true, "CLAW : %6.1f deg [%s]",
                         clawDeg, clawLabel);
    Brain.Screen.printAt(18, 130, true, "WRIST: %6.1f deg       ",
                         turnDeg);
    Brain.Screen.printAt(18, 158, true, "DR4B : %6.1f deg [%s] ",
                         dr4bAvg, dr4bBottomConfirmed ? "OK " : "EST");
    Brain.Screen.printAt(18, 186, true, "L / R: %5.0f / %5.0f deg",
                         dr4bL, dr4bR);

    if (thermal.alertLevel == 2) {
        Brain.Screen.setPenColor("#F87171"); // Bright red text when hot
    } else if (thermal.alertLevel == 1) {
        Brain.Screen.setPenColor("#FBBF24"); // Bright amber text when warm
    } else {
        Brain.Screen.setPenColor("#FFFFFF");
    }
    if (InertialSensor.installed()) {
        const double imuRot = InertialSensor.rotation(degrees) * IMU_ROTATION_SIGN;
        Brain.Screen.printAt(18, 214, true, "IMU:%+5.1fd MAX:%3.0fC ",
                             imuRot, thermal.hottestTempC);
    } else {
        Brain.Screen.printAt(18, 214, true, "IMU: NONE  MAX:%3.0fC ",
                             thermal.hottestTempC);
    }

    // --- Right Card: Speed, Match State & Lift Status ---
    const char *modeLabel = "MODE: DISABLED    ";
    if (Competition.isEnabled()) {
        modeLabel = Competition.isAutonomous() ? "MODE: AUTONOMOUS  " : "MODE: DRIVER CTRL ";
    }

    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(275, 166, true, "%s", modeLabel);

    // Blue & White Speed Bar Meter (x: 275..458, y: 174..190)
    const int speedBarWidth = (driveSpeedPercent * 177) / 100;
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#0A1E46");
    Brain.Screen.drawRectangle(275, 174, 183, 16);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#FFFFFF");
    Brain.Screen.drawRectangle(278, 177, speedBarWidth, 10);

    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(275, 214, true, "S:%3d%% C:%3.0f%% %s ",
                         driveSpeedPercent, getAntiTipDriveMultiplier(dr4bAvg) * 100.0,
                         driveReversed ? "REV" : "FWD");
}
