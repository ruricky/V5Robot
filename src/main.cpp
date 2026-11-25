/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Project:      Team 43093 WARRIOR BOTS - V5 Competition Code             */
/*    Description:  VEX V5 Competition Template (pre_auton / autonomous /     */
/*                  usercontrol) for Drivetrain, DR4B Lift, Adaptive Claw,    */
/*                  and Wrist Rotation. Total motor power: 77W (<= 88W R12).  */
/*    Author:       Rurik Garrett                                             */
/*                                                                            */
/*    Controls:                                                               */
/*      Axis3 / Axis2  : Tank Drive (left / right)                            */
/*      R2 / L2        : Drive Speed 70% (fast) / 40% (slow)                  */
/*      R1 / L1 (hold) : Manual DR4B Lift Up / Down (also ABORTS any macro!)  */
/*      X              : Toggle Adaptive Claw Open / Grip                     */
/*      X (double-tap) : Macro 1 - Close Claw -> Tiny DR4B Lift -> Back Up    */
/*      A              : Macro 2 - Close Claw -> Exact DR4B Height -> Push    */
/*      Y / B          : Wrist Toggle (0 <-> 180 deg) / Wrist Home (0 deg)    */
/*      Left / Right   : Smooth Manual Wrist Rotation                         */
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

// Drivetrain speed selection: R2 = 70%, L2 = 40%
const controller::button &SPEED_FAST_BUTTON        = Controller1.ButtonR2;
const controller::button &SPEED_SLOW_BUTTON        = Controller1.ButtonL2;
const int                 DRIVE_FAST_SPEED_PERCENT = 70;
const int                 DRIVE_SLOW_SPEED_PERCENT = 40;

int driveSpeedPercent = DRIVE_FAST_SPEED_PERCENT;

// ---- Anti-tip height-aware drivetrain settings ----
// Automatically caps max drive speed and softens acceleration/braking as the DR4B rises
// so a lighter chassis won't pitch or tip over while driving with the lift raised.
const double ANTITIP_START_HEIGHT_DEG     = 80.0;  // Below this height: normal full-speed driving
const double ANTITIP_MAX_HEIGHT_DEG       = 600.0; // At/above this height: full anti-tip protection
const double ANTITIP_MIN_SPEED_MULTIPLIER = 0.40;  // Max drive speed scales down to 40% at full height
const double DRIVE_SLEW_LOW_PCT_PER_SEC   = 500.0; // Brisk, smooth ramp when lift is down (~0.20s 0->100%)
const double DRIVE_SLEW_HIGH_PCT_PER_SEC  = 140.0; // Gentle anti-tip ramp when lift is high (~0.29s 0->40%)
const double DRIVE_BRAKE_SLEW_MULTIPLIER  = 1.25;  // Slightly faster (still smooth) decel when slowing down

double currentLeftDrivePct  = 0.0;
double currentRightDrivePct = 0.0;

double slewToward(double current, double target, double maxStep) {
    if (target > current + maxStep) return current + maxStep;
    if (target < current - maxStep) return current - maxStep;
    return target;
}

double getAntiTipHeightRatio(double liftDeg) {
    if (liftDeg <= ANTITIP_START_HEIGHT_DEG) return 0.0;
    if (liftDeg >= ANTITIP_MAX_HEIGHT_DEG)   return 1.0;
    return (liftDeg - ANTITIP_START_HEIGHT_DEG) /
           (ANTITIP_MAX_HEIGHT_DEG - ANTITIP_START_HEIGHT_DEG);
}

double getAntiTipDriveMultiplier(double liftDeg) {
    const double ratio = getAntiTipHeightRatio(liftDeg);
    return 1.0 - ratio * (1.0 - ANTITIP_MIN_SPEED_MULTIPLIER);
}

double getAntiTipDriveSlewRate(double liftDeg) {
    const double ratio = getAntiTipHeightRatio(liftDeg);
    return DRIVE_SLEW_LOW_PCT_PER_SEC -
           ratio * (DRIVE_SLEW_LOW_PCT_PER_SEC - DRIVE_SLEW_HIGH_PCT_PER_SEC);
}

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

void driveSide(motor& motorA, motor& motorB, double speed) {
    const double mag = (speed < 0.0) ? -speed : speed;
    if (mag < 1.0) {
        motorA.stop(vex::coast);
        motorB.stop(vex::coast);
        return;
    }
    directionType dir = (speed > 0.0) ? directionType::fwd : directionType::rev;
    motorA.spin(dir, mag, velocityUnits::pct);
    motorB.spin(dir, mag, velocityUnits::pct);
}

void updateSpeedDisplay() {
    Controller1.Screen.clearLine(3);
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("Speed: %d%%", driveSpeedPercent);
}

void setDriveSpeedFast() {
    if (!canRunDriverControl()) return;
    driveSpeedPercent = DRIVE_FAST_SPEED_PERCENT;
    updateSpeedDisplay();
}

void setDriveSpeedSlow() {
    if (!canRunDriverControl()) return;
    driveSpeedPercent = DRIVE_SLOW_SPEED_PERCENT;
    updateSpeedDisplay();
}

/* ========================================================================== */
/* ===================== CLAW & ROTATION SETTINGS =========================== */
/* ========================================================================== */

// ---- Smart Ports ----
const int CLAW_MOTOR_PORT     = PORT1;
const int ROTATION_MOTOR_PORT = PORT10;

// ---- Direction corrections ----
const bool CLAW_MOTOR_REVERSED     = false;
const bool ROTATION_MOTOR_REVERSED = false;

// ---- Buttons ----
const controller::button &CLAW_TOGGLE_BUTTON     = Controller1.ButtonX;
const controller::button &ROTATION_TOGGLE_BUTTON = Controller1.ButtonY;
const controller::button &ROTATION_HOME_BUTTON   = Controller1.ButtonB;
const controller::button &ROTATION_LEFT_BUTTON   = Controller1.ButtonLeft;
const controller::button &ROTATION_RIGHT_BUTTON  = Controller1.ButtonRight;

// ---- Claw target positions & adaptive grip ----
const double CLAW_OPEN_TARGET_DEG   = 0.0;
const double CLAW_MAX_CLOSE_DEG     = 360.0; // Max motor rotation when closing empty
const bool   CLAW_STARTS_OPEN       = true;

// ---- Rotation motor encoder target positions ----
const double ROTATION_HOME_TARGET_DEG   = 0.0;
const double ROTATION_TURNED_TARGET_DEG = 180.0;
const bool   ROTATION_STARTS_HOME       = true;

// ---- Claw tuning, firm active grip & thermal protection ----
const double CLAW_OPEN_SPEED_PERCENT      = 65.0;  // Opening speed
const double CLAW_CLOSE_SPEED_PERCENT     = 80.0;  // Firm closing speed so jaws seat solidly onto cones
const double CLAW_GRIP_STALL_DEG          = 1.5;   // Jaws considered contacted if < 1.5 deg movement
const int    CLAW_GRIP_DETECT_MS          = 120;   // Contact confirmation window after spin-up
const int    CLAW_SPINUP_GRACE_MS         = 200;   // Initial spin-up time so motor always starts moving

// Stage 1: Brief firm cinch pulse right after contact to remove gear backlash & cone wiggle
const double CLAW_CINCH_VOLTS             = 8.5;   // Strong short clamp to seat the cone firmly
const int    CLAW_CINCH_TIME_MS           = 160;   // Short pulse duration so 5.5W motor stays cool
const int    CLAW_SETTLE_TIME_MS          = 60;    // Brief settle before locking baseline grip angle

// Stage 2: Low-heat continuous preload + automatic bump re-cinch + cooldown fallback
const double CLAW_HOLD_SQUEEZE_VOLTS      = 3.8;   // Low-heat steady inward preload (~10% of stall heat)
const double CLAW_WARM_SQUEEZE_VOLTS      = 2.4;   // Lighter preload if claw motor gets warm
const double CLAW_RECINCH_SLIP_DEG        = 2.0;   // Auto re-cinch if a bump pries jaws open > 2 deg
const double CLAW_RECINCH_VOLTS           = 7.5;   // Recovery clamp voltage during a bump
const double CLAW_WARM_RECINCH_VOLTS      = 5.5;   // Reduced recovery clamp voltage if warm
const int    CLAW_RECINCH_MAX_MS          = 200;   // Max length of one bump re-cinch pulse
const int    CLAW_RECINCH_COOLDOWN_MS     = 800;   // Minimum gap between bump re-cinch pulses
const int    CLAW_ACTIVE_HOLD_MAX_MS      = 12000; // After 12s continuous hold, drop to zero-heat hold (still catches bumps)
const int    CLAW_PASSIVE_HOLD_TORQUE_PCT = 75;    // Passive hold torque after 12s cooldown
const int    CLAW_EMPTY_HOLD_TORQUE_PCT   = 50;    // Passive hold torque when closed empty
const int    CLAW_HOT_HOLD_TORQUE_PCT     = 60;    // Safe passive hold torque if claw motor gets hot

// Claw-specific thermal thresholds (5.5W motor — stays well below VEX's 55C throttle)
const double CLAW_TEMP_WARM_C             = 42.0;  // Step down active squeeze voltage
const double CLAW_TEMP_HOT_C              = 48.0;  // Cut active squeeze completely and switch to cool hold
const double CLAW_TEMP_RESUME_C           = 44.0;  // Hysteresis before re-enabling active squeeze

// ---- Robot-wide motor overheat warning thresholds (VEX throttles power at 55C) ----
const double MOTOR_TEMP_WARN_C            = 48.0;  // Early amber warning on Brain + Controller
const double MOTOR_TEMP_HOT_C             = 54.0;  // Critical red alert + Controller rumble
const double MOTOR_TEMP_CLEAR_C           = 45.0;  // Hysteresis before clearing warning
const int    MOTOR_OVERHEAT_RUMBLE_MS     = 6000;  // Repeat rumble interval while critical

// ---- Rotation tuning ----
const double ROTATION_KP                        = 0.50;
const double ROTATION_MIN_SPEED_PERCENT         = 12.0;
const double ROTATION_MAX_SPEED_PERCENT         = 50.0;
const double ROTATION_MANUAL_SPEED_PERCENT      = 20.0;  // Slower manual turn speed for smooth control
const double ROTATION_MANUAL_ACCEL_PCT_PER_SEC  = 80.0;  // Gentle ramp-up (~0.25s 0->20%) so taps don't jerk
const double ROTATION_MANUAL_DECEL_PCT_PER_SEC  = 120.0; // Smooth stop cushion (~0.17s 20%->0) before braking

// ---- Stall / grip detection ----
const double STALL_POSITION_THRESHOLD_DEG = 1.0;
const int    STALL_TIME_MS                = 250;

// ---- Shared accuracy and safety ----
const double    TARGET_TOLERANCE_DEG     = 2.0;
const int       MOVEMENT_TIMEOUT_MS      = 3500;
const int       CONTROL_LOOP_DELAY_MS    = 10;
const int       TELEMETRY_UPDATE_MS      = 200;
const int       MOTOR_MAX_TORQUE_PERCENT = 100;
const brakeType TARGET_STOP_MODE         = hold;
const brakeType FAULT_STOP_MODE          = brake;

/* ========================================================================== */
/* ===================== DR4B LIFT SETTINGS ================================= */
/* ========================================================================== */

// ---- Smart Ports ----
const int DR4B_LEFT_MOTOR_PORT  = PORT16;
const int DR4B_RIGHT_MOTOR_PORT = PORT6;

// ---- Direction corrections (Reversed so Up is Up and Down is Down) ----
const bool DR4B_LEFT_MOTOR_REVERSED  = false;
const bool DR4B_RIGHT_MOTOR_REVERSED = true;

// ---- Buttons ----
const controller::button &DR4B_UP_BUTTON   = Controller1.ButtonR1; // Hold to lift DR4B up
const controller::button &DR4B_DOWN_BUTTON = Controller1.ButtonL1; // Hold to lower DR4B down

// ---- Manual DR4B upper soft limit ----
const double DR4B_MAX_LIMIT_DEG = 650.0; // Soft upper ceiling for manual R1

/* ---- DR4B Height Presets (commented out - using manual height control only) ----
const controller::button &DR4B_STEP_UP_BUTTON   = Controller1.ButtonL1; // Next height up (0 -> H1 -> H2 -> H3 -> H4)
const controller::button &DR4B_STEP_DOWN_BUTTON = Controller1.ButtonL2; // Next height down (H4 -> H3 -> H2 -> H1 -> 0)

const double DR4B_BOTTOM_TARGET_DEG = 0.0;   // Preset 0: Bottom / Zero Point
const double DR4B_HEIGHT_1_DEG      = 150.0; // Preset 1: Low height
const double DR4B_HEIGHT_2_DEG      = 300.0; // Preset 2: Mid-Low height
const double DR4B_HEIGHT_3_DEG      = 450.0; // Preset 3: Mid-High height
const double DR4B_HEIGHT_4_DEG      = 600.0; // Preset 4: High / Max preset height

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
---- End DR4B Height Presets ---- */

// ---- Startup auto-homing settings ----
const bool   DR4B_AUTO_HOME_AT_STARTUP  = true; // Set false to zero at rest without driving down
const double DR4B_HOMING_SPEED_PERCENT  = 30.0; // Smooth downward speed to reach bottom stop bar
const int    DR4B_HOMING_TORQUE_PERCENT = 75;   // Strong enough to overcome fresh rubber bands evenly
const int    DR4B_HOMING_GRACE_MS       = 350;  // Spin-up grace period before checking for stop bar
const int    DR4B_HOMING_STALL_TIME_MS  = 250;  // Both motors must stay stopped this long to confirm stop bar
const double DR4B_HOMING_STALL_DEG      = 1.5;  // Max deg movement considered stopped against stop bar
const int    DR4B_HOMING_TIMEOUT_MS     = 8000; // Plenty of time even when starting from full height

// ---- DR4B tuning (smooth anti-jolt motion for lighter chassis) ----
const double    DR4B_SYNC_KP                   = 0.20;
const double    DR4B_MANUAL_UP_SPEED_PERCENT   = 60.0;  // Smooth manual up speed
const double    DR4B_MANUAL_DOWN_SPEED_PERCENT = 38.0;  // Smooth manual down speed
const double    DR4B_ACCEL_RATE_PCT_PER_SEC    = 140.0; // Smooth takeoff ramp (~0.43s from 0 to 60%)
const double    DR4B_DECEL_RATE_PCT_PER_SEC    = 180.0; // Smooth stop cushion (~0.33s from 60% to 0)
const double    DR4B_SOFT_LIMIT_ZONE_DEG       = 70.0;  // Slows gently near top ceiling & bottom stop bar
const double    DR4B_SOFT_ZONE_MIN_SPEED_PCT   = 18.0;  // Gentle landing speed inside soft zone
const brakeType DR4B_STOP_MODE                 = hold;

/* ---- DR4B Preset-Only Tuning (commented out - using manual height control only) ----
const double DR4B_KP                     = 0.30; // Gentle approach into presets
const double DR4B_MIN_SPEED_PERCENT      = 6.0;  // Soft final creep to target
const double DR4B_MAX_UP_SPEED_PERCENT   = 60.0; // Smooth capped upward preset speed
const double DR4B_MAX_DOWN_SPEED_PERCENT = 40.0; // Gentler downward speed so gravity + motor don't slam
const int    DR4B_STALL_GRACE_MS         = 350;  // Spin-up grace before stall check on presets
const int    DR4B_PRESET_TIMEOUT_MS      = 5500; // Timeout for full-range smooth preset moves
const double DR4B_TARGET_TOLERANCE_DEG   = 5.0;
const double DR4B_PRESET_STEP_MARGIN_DEG = 10.0; // Margin so step buttons skip current preset even with slight sag
---- End DR4B Preset-Only Tuning ---- */

/* ========================================================================== */
/* ===================== MACRO SETTINGS (EASY TUNING) ======================= */
/* ========================================================================== */
// Universal Rule: Pressing L1 or R1 at ANY point immediately aborts any
// running macro and seamlessly returns full manual control to the driver.

// ---- Macro Triggers ----
const controller::button &MACRO_PUSH_BUTTON = Controller1.ButtonA; // Macro 2: Bar-Push
const int MACRO_XX_DOUBLE_CLICK_MS          = 400; // Max ms between 1st & 2nd X tap

// ---- Drivetrain Geometry (4.0" wheels, direct 1:1 motor-to-wheel axles) ----
const double DRIVE_WHEEL_DIAMETER_IN = 4.0;  // Wheel diameter in inches
const double DRIVE_GEAR_RATIO        = 1.0;  // Motor revs per 1 wheel rev (direct drive = 1.0)
const double MACRO_DRIVE_STRAIGHT_KP = 0.25; // Keeps left & right sides driving straight

// ---- Macro 1: Double-Click X (Close Claw -> Tiny DR4B Lift -> Short Back-Up) ----
const double MACRO_XX_LIFT_DELTA_DEG    = 20.0;  // How far UP the DR4B lifts (~0.5-1 in; tune up/down)
const double MACRO_XX_LIFT_SPEED_PCT    = 40.0;  // Lift speed for the short hop (%)
const double MACRO_XX_BACKUP_INCHES     = 2.5;   // How far BACK the robot drives (inches)
const double MACRO_XX_BACKUP_SPEED_PCT  = 35.0;  // Reverse drive speed (%)
const double MACRO_XX_BACKUP_ACCEL_PPS  = 240.0; // Smooth reverse ramp (% per sec)
const int    MACRO_XX_BACKUP_TIMEOUT_MS = 1800;  // Safety timeout if blocked behind robot

// ---- Macro 2: Button A (Close Claw -> Exact DR4B Height -> Forward Bar-Push) ----
// Tip for millimeter height tuning: jog DR4B with R1/L1 right to the bar, read
// "DR4B : xxx.x deg" off the Brain screen, and type that exact number below!
const double MACRO_PUSH_TARGET_HEIGHT_DEG = 240.0; // Exact absolute DR4B target height (deg from 0)
const double MACRO_PUSH_DRIVE_SPEED_PCT   = 55.0;  // Forward push speed (%)
const double MACRO_PUSH_DRIVE_INCHES      = 14.0;  // Max forward travel distance (inches)
const double MACRO_PUSH_ACCEL_PPS         = 220.0; // Smooth ramp so raised DR4B won't tip
const int    MACRO_PUSH_CONTACT_HOLD_MS   = 250;   // Extra ms to push after contacting the bar
const int    MACRO_PUSH_STALL_GRACE_MS    = 250;   // Spin-up grace before checking bar contact
const double MACRO_PUSH_STALL_DEG         = 2.0;   // Wheel deg movement threshold for bar contact
const int    MACRO_PUSH_STALL_WINDOW_MS   = 100;   // Contact confirmation window (ms)
const int    MACRO_PUSH_TIMEOUT_MS        = 2500;  // Hard safety timeout for forward push

// ---- Precision DR4B PID Tuning (Millimeter-Level Repeatability) ----
const double DR4B_PREC_KP               = 0.55; // Proportional gain for crisp approach
const double DR4B_PREC_KI               = 1.20; // Integral gain (%/(deg*s)) eliminates gravity/band sag
const double DR4B_PREC_KD               = 0.04; // Derivative damping prevents overshoot
const double DR4B_PREC_INTEGRAL_ZONE    = 25.0; // Only integrate within +/-25 deg of target
const double DR4B_PREC_INTEGRAL_MAX_PCT = 14.0; // Anti-windup cap (%)
const double DR4B_PREC_MIN_SPEED_PCT    = 3.5;  // Gentle stiction nudge near target
const double DR4B_PREC_MAX_UP_PCT       = 55.0; // Max upward speed during precision lift
const double DR4B_PREC_MAX_DOWN_PCT     = 38.0; // Max downward speed during precision move
const double DR4B_PREC_TOLERANCE_DEG    = 1.0;  // Millimeter-class accuracy band (+/- 1.0 motor deg)
const int    DR4B_PREC_SETTLE_MS        = 100;  // Must hold inside band this long before finishing
const int    DR4B_PREC_STALL_GRACE_MS   = 350;  // Spin-up grace before stall protection
const int    DR4B_PREC_STALL_TIME_MS    = 450;  // Stall confirmation window (ms)
const int    DR4B_PREC_TIMEOUT_MS       = 4500; // Hard safety timeout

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

motor ClawMotor     = motor(CLAW_MOTOR_PORT,     CLAW_MOTOR_REVERSED);
motor RotationMotor = motor(ROTATION_MOTOR_PORT, ROTATION_MOTOR_REVERSED);

TwoPositionToggle clawState(CLAW_OPEN_TARGET_DEG,
                            CLAW_MAX_CLOSE_DEG,
                            CLAW_STARTS_OPEN);

TwoPositionToggle rotationState(ROTATION_HOME_TARGET_DEG,
                                ROTATION_TURNED_TARGET_DEG,
                                ROTATION_STARTS_HOME);

volatile bool clawIsMoving          = false;
volatile bool rotationIsMoving      = false;
double        currentRotationCmdPct = 0.0; // Signed smoothed manual rotation speed (+ = right/fwd, - = left/rev)

// Shared macro coordination state (all macros abort immediately on L1/R1)
enum class MacroAction {
    none,
    clawToggle,
    xxLiftAndBackOnly,
    barPush
};

volatile bool        macroIsRunning        = false;
volatile bool        driveIsMacroActive    = false;
volatile bool        clawClosingInProgress = false;
volatile bool        xxUpgradeRequested    = false;
volatile MacroAction pendingMacroAction    = MacroAction::none;
double               lastClawXPressMs      = 0.0;
double               lastClawCloseStartMs  = 0.0;

// Universal abort check for ALL macros: L1 or R1 (or field disable) instantly aborts
bool isMacroAbortRequested() {
    return !canRunDriverControl() ||
           DR4B_UP_BUTTON.pressing() ||
           DR4B_DOWN_BUTTON.pressing();
}

void resetMacroState() {
    macroIsRunning        = false;
    driveIsMacroActive    = false;
    clawClosingInProgress = false;
    xxUpgradeRequested    = false;
    pendingMacroAction    = MacroAction::none;
    lastClawXPressMs      = 0.0;
    lastClawCloseStartMs  = 0.0;
}

// Active claw grip & thermal cooldown state
bool   clawActiveGripEnabled = false;
bool   clawInThermalCooldown = false;
bool   clawInPassiveHold     = false;
bool   clawRecinching        = false;
double clawTightestPosDeg    = 0.0;
double clawGripStartMs       = 0.0;
double clawRecinchStartMs    = 0.0;
double clawLastRecinchEndMs  = 0.0;

void resetClawGripState() {
    clawActiveGripEnabled = false;
    clawInThermalCooldown = false;
    clawInPassiveHold     = false;
    clawRecinching        = false;
}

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

double getClawPositionDeg() {
    return ClawMotor.position(degrees);
}

// Helper to finish gripping an object: applies a brief firm cinch to remove cone wiggle,
// then hands off to low-heat active preload (or safe cool hold if the 5.5W motor is hot).
MoveResult engageFirmClawGrip() {
    const double tempC = ClawMotor.temperature(temperatureUnits::celsius);

    if (tempC >= CLAW_TEMP_HOT_C) {
        ClawMotor.setMaxTorque(CLAW_HOT_HOLD_TORQUE_PCT, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        clawTightestPosDeg    = ClawMotor.position(degrees);
        clawGripStartMs       = Brain.Timer.time(msec);
        clawLastRecinchEndMs  = clawGripStartMs;
        clawActiveGripEnabled = true;
        clawInThermalCooldown = true;
        clawInPassiveHold     = true;
        clawRecinching        = false;
        return MoveResult::reachedTarget;
    }

    // Stage 1: Short high-force cinch pulse so cone seats tightly with zero gear backlash
    const double cinchStartMs = Brain.Timer.time(msec);
    ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    ClawMotor.spin(forward, CLAW_CINCH_VOLTS, voltageUnits::volt);
    while (Brain.Timer.time(msec) - cinchStartMs < CLAW_CINCH_TIME_MS) {
        if (!Competition.isEnabled() || (macroIsRunning && isMacroAbortRequested())) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }
        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::deviceDisconnected;
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    // Transition to low-heat inward preload and let any tiny elastic springback settle
    const double preloadV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                        : CLAW_HOLD_SQUEEZE_VOLTS;
    ClawMotor.spin(forward, preloadV, voltageUnits::volt);
    const double settleStartMs = Brain.Timer.time(msec);
    while (Brain.Timer.time(msec) - settleStartMs < CLAW_SETTLE_TIME_MS) {
        if (!Competition.isEnabled() || (macroIsRunning && isMacroAbortRequested())) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    clawTightestPosDeg    = ClawMotor.position(degrees);
    clawGripStartMs       = Brain.Timer.time(msec);
    clawLastRecinchEndMs  = clawGripStartMs;
    clawActiveGripEnabled = true;
    clawInThermalCooldown = false;
    clawInPassiveHold     = false;
    clawRecinching        = false;
    return MoveResult::reachedTarget;
}

// Adaptive claw close: spins forward until jaws wrap around a cone (or hit empty limit),
// then engages firm zero-wiggle grip with multi-layer motor thermal protection.
MoveResult closeClawOnAnyObject() {
    resetClawGripState();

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
        if (!Competition.isEnabled() || (macroIsRunning && isMacroAbortRequested())) {
            ClawMotor.stop(FAULT_STOP_MODE);
            resetClawGripState();
            return MoveResult::cancelled;
        }

        if (!ClawMotor.installed()) {
            ClawMotor.stop(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = ClawMotor.position(degrees);
        const double traveled   = currentPos - startPos;

        // Reached max close travel limit (closed empty) — passive hold only so motor stays cool
        if ((traveled < 0.0 ? -traveled : traveled) >= CLAW_MAX_CLOSE_DEG) {
            ClawMotor.setMaxTorque(CLAW_EMPTY_HOLD_TORQUE_PCT, percent);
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
                // Jaws wrapped around cone! Apply firm cinch and low-heat active hold.
                return engageFirmClawGrip();
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= MOVEMENT_TIMEOUT_MS) {
            return engageFirmClawGrip();
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Called every 20 ms during Driver Control while gripping a cone:
//  - Maintains gentle low-heat inward preload so cones can't wiggle
//  - Automatically re-cinches briefly if a bump pries the jaws back
//  - Drops to zero-heat passive hold after 12s or immediately if the 5.5W motor gets hot
void maintainClawGrip() {
    if (clawIsMoving || clawState.isAtFirst() || !clawActiveGripEnabled || !ClawMotor.installed()) {
        return;
    }

    const double nowMs  = Brain.Timer.time(msec);
    const double curPos = ClawMotor.position(degrees);
    const double tempC  = ClawMotor.temperature(temperatureUnits::celsius);

    // If the cone settles deeper into the jaws, lock in the new tighter baseline
    if (curPos > clawTightestPosDeg) {
        clawTightestPosDeg = curPos;
    }

    // Layer 1: Live temperature guard (protects 5.5W motor well below VEX's 55C throttle)
    if (!clawInThermalCooldown && tempC >= CLAW_TEMP_HOT_C) {
        clawInThermalCooldown = true;
        clawRecinching        = false;
        clawInPassiveHold     = true;
        ClawMotor.setMaxTorque(CLAW_HOT_HOLD_TORQUE_PCT, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        showControllerLine(2, "Claw: COOL HOLD");
        return;
    }
    if (clawInThermalCooldown) {
        if (tempC <= CLAW_TEMP_RESUME_C) {
            clawInThermalCooldown = false;
            // Stay in passive hold until a bump or new grab so we don't immediately re-heat
        } else {
            return;
        }
    }

    // Layer 2: Active bump re-cinch (brief high-force pulse if a bump opens the jaws > 2 deg)
    if (clawRecinching) {
        if (curPos >= clawTightestPosDeg - 0.5 || (nowMs - clawRecinchStartMs) >= CLAW_RECINCH_MAX_MS) {
            clawRecinching       = false;
            clawLastRecinchEndMs = nowMs;
            clawTightestPosDeg   = curPos;
            if (clawInPassiveHold) {
                ClawMotor.setMaxTorque(CLAW_PASSIVE_HOLD_TORQUE_PCT, percent);
                ClawMotor.stop(TARGET_STOP_MODE);
            } else {
                const double holdV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                                 : CLAW_HOLD_SQUEEZE_VOLTS;
                ClawMotor.spin(forward, holdV, voltageUnits::volt);
            }
        } else {
            const double recinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_RECINCH_VOLTS
                                                                : CLAW_RECINCH_VOLTS;
            ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
            ClawMotor.spin(forward, recinchV, voltageUnits::volt);
        }
        return;
    }

    if (curPos < clawTightestPosDeg - CLAW_RECINCH_SLIP_DEG &&
        (nowMs - clawLastRecinchEndMs) >= CLAW_RECINCH_COOLDOWN_MS) {
        clawRecinching     = true;
        clawRecinchStartMs = nowMs;
        const double recinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_RECINCH_VOLTS
                                                            : CLAW_RECINCH_VOLTS;
        ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
        ClawMotor.spin(forward, recinchV, voltageUnits::volt);
        return;
    }

    // Layer 3: Time-based cooldown after 12s continuous grip -> zero-heat passive hold
    if (!clawInPassiveHold && (nowMs - clawGripStartMs) >= CLAW_ACTIVE_HOLD_MAX_MS) {
        clawInPassiveHold = true;
        ClawMotor.setMaxTorque(CLAW_PASSIVE_HOLD_TORQUE_PCT, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        return;
    }

    // Normal low-heat steady inward preload
    if (!clawInPassiveHold) {
        const double holdV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                         : CLAW_HOLD_SQUEEZE_VOLTS;
        ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
        ClawMotor.spin(forward, holdV, voltageUnits::volt);
    }
}

// Adaptive claw open: spins reverse until back at open zero point (or physical open stop),
// then re-zeros the open position so every subsequent grip starts from a clean 0.0 deg.
MoveResult openClawAdaptive() {
    resetClawGripState();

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
    ClawMotor.spin(reverse, CLAW_OPEN_SPEED_PERCENT, percent);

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
                // Reached physical open stop; re-zero motor encoder here
                ClawMotor.stop(TARGET_STOP_MODE);
                ClawMotor.setPosition(0.0, degrees);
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

// Note: Claw toggle & double-click X macro are dispatched via onClawXPressed()
// and macroWorkerTask() in the Macro Engine section below.

// Smoothly ramps manual wrist rotation speed (+ = right/fwd, - = left/rev) to prevent jerks
void updateRotationSmoothOutput(double targetSignedPct, double dtSec) {
    const double curAbs = (currentRotationCmdPct < 0.0) ? -currentRotationCmdPct : currentRotationCmdPct;
    const double tgtAbs = (targetSignedPct       < 0.0) ? -targetSignedPct       : targetSignedPct;
    const bool   sameDir = (currentRotationCmdPct * targetSignedPct >= 0.0);
    const bool   isAccelerating = sameDir && (tgtAbs > curAbs);

    const double rate = isAccelerating ? ROTATION_MANUAL_ACCEL_PCT_PER_SEC
                                       : ROTATION_MANUAL_DECEL_PCT_PER_SEC;
    currentRotationCmdPct = slewToward(currentRotationCmdPct, targetSignedPct, rate * dtSec);

    const double outAbs = (currentRotationCmdPct < 0.0) ? -currentRotationCmdPct : currentRotationCmdPct;
    if (outAbs < 1.0 && tgtAbs < 0.1) {
        currentRotationCmdPct = 0.0;
        RotationMotor.stop(brake);
    } else if (currentRotationCmdPct > 0.0) {
        RotationMotor.spin(forward, currentRotationCmdPct, percent);
    } else {
        RotationMotor.spin(reverse, -currentRotationCmdPct, percent);
    }
}

void toggleRotation() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving      = true;
    currentRotationCmdPct = 0.0;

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

    currentRotationCmdPct = 0.0;
    rotationIsMoving      = false;
}

void rotateToHome() {
    if (!canRunDriverControl() || rotationIsMoving) return;
    rotationIsMoving      = true;
    currentRotationCmdPct = 0.0;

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

    currentRotationCmdPct = 0.0;
    rotationIsMoving      = false;
}

// =====================================================================
// DR4B lift logic
// =====================================================================

motor Dr4bLeftMotor  = motor(DR4B_LEFT_MOTOR_PORT,  gearSetting::ratio18_1, DR4B_LEFT_MOTOR_REVERSED);
motor Dr4bRightMotor = motor(DR4B_RIGHT_MOTOR_PORT, gearSetting::ratio18_1, DR4B_RIGHT_MOTOR_REVERSED);

volatile bool dr4bIsMoving       = false;
bool          dr4bHomed          = false;
bool          dr4bIsHolding      = false; // True once hold is latched so stop(hold) is NOT re-called every 20 ms
// int        dr4bPresetIndex    = 0;   // Commented out - using manual height control only
double        currentDr4bCmdPct  = 0.0; // Signed smoothed DR4B speed (+ = up, - = down)

bool dr4bDevicesInstalled() {
    return Dr4bLeftMotor.installed() && Dr4bRightMotor.installed();
}

double getDr4bPositionDeg() {
    return (Dr4bLeftMotor.position(degrees) + Dr4bRightMotor.position(degrees)) / 2.0;
}

void stopDr4b(brakeType mode) {
    Dr4bLeftMotor.stop(mode);
    Dr4bRightMotor.stop(mode);
    dr4bIsHolding = (mode == hold);
}

double clampPercent(double value, double minVal, double maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

void spinDr4bSynced(directionType dir, double speedPercent) {
    dr4bIsHolding = false;

    const double diff       = Dr4bLeftMotor.position(degrees) - Dr4bRightMotor.position(degrees);
    const double sign       = (dir == forward) ? 1.0 : -1.0;
    const double maxTrim    = clampPercent(speedPercent * 0.45, 0.0, 15.0);
    const double syncOffset = clampPercent(sign * diff * DR4B_SYNC_KP, -maxTrim, maxTrim);

    const double leftSpeed  = clampPercent(speedPercent - syncOffset, 0.0, 100.0);
    const double rightSpeed = clampPercent(speedPercent + syncOffset, 0.0, 100.0);

    Dr4bLeftMotor.spin(dir, leftSpeed, percent);
    Dr4bRightMotor.spin(dir, rightSpeed, percent);
}

// Smoothly ramps currentDr4bCmdPct toward targetSignedPct (+ = up, - = down) to prevent jolts.
// Latches stopDr4b(hold) ONCE on stop instead of calling it every 20 ms (which resets V5 hold
// setpoints and lets fresh rubber bands creep one side higher than the other while idle).
void updateDr4bSmoothOutput(double targetSignedPct, double dtSec) {
    const double curAbs = (currentDr4bCmdPct < 0.0) ? -currentDr4bCmdPct : currentDr4bCmdPct;
    const double tgtAbs = (targetSignedPct   < 0.0) ? -targetSignedPct   : targetSignedPct;
    const bool   sameDir = (currentDr4bCmdPct * targetSignedPct >= 0.0);
    const bool   isAccelerating = sameDir && (tgtAbs > curAbs);

    const double rate = isAccelerating ? DR4B_ACCEL_RATE_PCT_PER_SEC : DR4B_DECEL_RATE_PCT_PER_SEC;
    currentDr4bCmdPct = slewToward(currentDr4bCmdPct, targetSignedPct, rate * dtSec);

    const double outAbs = (currentDr4bCmdPct < 0.0) ? -currentDr4bCmdPct : currentDr4bCmdPct;
    if (outAbs < 2.0 && tgtAbs < 0.1) {
        currentDr4bCmdPct = 0.0;
        if (!dr4bIsHolding) {
            stopDr4b(DR4B_STOP_MODE);
        }
    } else if (currentDr4bCmdPct > 0.0) {
        spinDr4bSynced(forward, currentDr4bCmdPct);
    } else {
        spinDr4bSynced(reverse, -currentDr4bCmdPct);
    }
}

// Automatically lowers the DR4B evenly (synced) until BOTH motors rest firmly on the
// physical bottom stop bar, then zeros both encoders right there and latches hold once.
// Uses synced drive + 75% torque so fresh/strong rubber bands never stall one side higher.
void homeDr4bAtStartup() {
    if (!canRunDriverControl() || !dr4bDevicesInstalled()) {
        return;
    }

    if (!DR4B_AUTO_HOME_AT_STARTUP) {
        Dr4bLeftMotor.setPosition(0.0, degrees);
        Dr4bRightMotor.setPosition(0.0, degrees);
        dr4bHomed         = true;
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
        showControllerLine(1, "DR4B: 0 (REST)");
        return;
    }

    dr4bIsMoving      = true;
    dr4bIsHolding     = false;
    currentDr4bCmdPct = 0.0;
    showControllerLine(1, "DR4B: HOMING...");

    // Zero encoders at level rest before lowering so synced homing keeps both sides dead-level
    Dr4bLeftMotor.setPosition(0.0, degrees);
    Dr4bRightMotor.setPosition(0.0, degrees);

    Dr4bLeftMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(DR4B_HOMING_TORQUE_PERCENT, percent);

    const double startTimeMs = Brain.Timer.time(msec);
    double lastLeftPos       = Dr4bLeftMotor.position(degrees);
    double lastRightPos      = Dr4bRightMotor.position(degrees);
    double lastPosCheckMs    = startTimeMs;
    double cmdSpeed          = 0.0;
    bool   homingCancelled   = false;
    bool   reachedStopBar    = false;

    const double accelStep = DR4B_ACCEL_RATE_PCT_PER_SEC * (CONTROL_LOOP_DELAY_MS / 1000.0);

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

        // Smooth synced downward ramp so both sides stay level against fresh rubber bands
        cmdSpeed = slewToward(cmdSpeed, DR4B_HOMING_SPEED_PERCENT, accelStep);
        spinDr4bSynced(reverse, cmdSpeed);

        const double nowMs       = Brain.Timer.time(msec);
        const double curLeftPos  = Dr4bLeftMotor.position(degrees);
        const double curRightPos = Dr4bRightMotor.position(degrees);

        // Keep refreshing baseline during initial spin-up grace period so we never false-trigger mid-air
        if (nowMs - startTimeMs < DR4B_HOMING_GRACE_MS) {
            lastLeftPos    = curLeftPos;
            lastRightPos   = curRightPos;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= DR4B_HOMING_STALL_TIME_MS) {
            const double movedL    = curLeftPos  - lastLeftPos;
            const double movedR    = curRightPos - lastRightPos;
            const double movedLAbs = (movedL < 0.0) ? -movedL : movedL;
            const double movedRAbs = (movedR < 0.0) ? -movedR : movedR;

            if (movedLAbs < DR4B_HOMING_STALL_DEG && movedRAbs < DR4B_HOMING_STALL_DEG) {
                // Both sides have firmly reached the physical bottom stop bar
                reachedStopBar = true;
                break;
            }

            lastLeftPos    = curLeftPos;
            lastRightPos   = curRightPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= DR4B_HOMING_TIMEOUT_MS) {
            break;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    if (!homingCancelled) {
        // Use brake (not coast) briefly so gear preload relaxes without rubber bands bouncing
        // the lift up off the stop bar, then zero both encoders right on the stop bar and latch hold.
        stopDr4b(brake);
        wait(50, msec);
        Dr4bLeftMotor.setPosition(0.0, degrees);
        Dr4bRightMotor.setPosition(0.0, degrees);
        // dr4bPresetIndex = 0; // Commented out - using manual height control only
        dr4bHomed         = true;
        currentDr4bCmdPct = 0.0;
        showControllerLine(1, reachedStopBar ? "DR4B: 0 (ZEROED)" : "DR4B: HOME TMOUT");
    }

    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    stopDr4b(DR4B_STOP_MODE);

    dr4bIsMoving = false;
}

/* ---- DR4B Height Preset Functions (commented out - using manual height control only) ----
MoveResult moveDr4bToTarget(double targetDegrees) {
    const double startTimeMs = Brain.Timer.time(msec);
    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;

    double lastPos        = getDr4bPositionDeg();
    double lastPosCheckMs = startTimeMs;

    while (true) {
        if (!Competition.isEnabled()) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        if (!dr4bDevicesInstalled()) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        if (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()) {
            // Leave currentDr4bCmdPct intact so manual control smoothly takes over without jolting
            return MoveResult::cancelled;
        }

        const double currentPos   = getDr4bPositionDeg();
        const double errorDegrees = targetDegrees - currentPos;

        if ((errorDegrees < 0.0 ? -errorDegrees : errorDegrees) <= DR4B_TARGET_TOLERANCE_DEG) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(DR4B_STOP_MODE);
            return MoveResult::reachedTarget;
        }

        const double nowMs = Brain.Timer.time(msec);
        if (nowMs - startTimeMs < DR4B_STALL_GRACE_MS) {
            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        } else if (nowMs - lastPosCheckMs >= STALL_TIME_MS) {
            const double moved    = currentPos - lastPos;
            const double movedAbs = moved < 0.0 ? -moved : moved;

            if (movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                currentDr4bCmdPct = 0.0;
                stopDr4b(DR4B_STOP_MODE);
                // If heading to bottom (0 deg) and stopped against the physical stop bar, treat as reached
                if (targetDegrees <= DR4B_BOTTOM_TARGET_DEG + 0.1 && currentPos <= 20.0) {
                    return MoveResult::reachedTarget;
                }
                return MoveResult::timedOut;
            }

            lastPos        = currentPos;
            lastPosCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= DR4B_PRESET_TIMEOUT_MS) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::timedOut;
        }

        const double maxSpeed = (errorDegrees > 0.0)
                                    ? DR4B_MAX_UP_SPEED_PERCENT
                                    : DR4B_MAX_DOWN_SPEED_PERCENT;
        const double desiredMag =
            clampedControlPercent(errorDegrees,
                                  DR4B_KP,
                                  DR4B_MIN_SPEED_PERCENT,
                                  maxSpeed);
        const double desiredSigned = (errorDegrees > 0.0) ? desiredMag : -desiredMag;

        updateDr4bSmoothOutput(desiredSigned, dtSec);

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

int findNearestDr4bPresetIndex(double posDeg) {
    int    bestIndex = 0;
    double bestDist  = posDeg - DR4B_PRESET_TARGETS[0];
    if (bestDist < 0.0) bestDist = -bestDist;

    for (int i = 1; i < DR4B_NUM_PRESETS; i++) {
        double dist = posDeg - DR4B_PRESET_TARGETS[i];
        if (dist < 0.0) dist = -dist;
        if (dist < bestDist) {
            bestDist  = dist;
            bestIndex = i;
        }
    }
    return bestIndex;
}

void stepDr4bHeightUp() {
    if (!canRunDriverControl()) return;
    const double currentPos = getDr4bPositionDeg();

    for (int i = 0; i < DR4B_NUM_PRESETS; i++) {
        if (DR4B_PRESET_TARGETS[i] > currentPos + DR4B_PRESET_STEP_MARGIN_DEG) {
            moveDr4bToPresetIndex(i);
            return;
        }
    }

    const int topIdx = DR4B_NUM_PRESETS - 1;
    if (currentPos < DR4B_PRESET_TARGETS[topIdx] - DR4B_TARGET_TOLERANCE_DEG) {
        moveDr4bToPresetIndex(topIdx);
    }
}

void stepDr4bHeightDown() {
    if (!canRunDriverControl()) return;
    const double currentPos = getDr4bPositionDeg();

    for (int i = DR4B_NUM_PRESETS - 1; i >= 0; i--) {
        if (DR4B_PRESET_TARGETS[i] < currentPos - DR4B_PRESET_STEP_MARGIN_DEG) {
            moveDr4bToPresetIndex(i);
            return;
        }
    }

    if (currentPos > DR4B_PRESET_TARGETS[0] + DR4B_TARGET_TOLERANCE_DEG) {
        moveDr4bToPresetIndex(0);
    }
}
---- End DR4B Height Preset Functions ---- */

// =====================================================================
// Macro Engine (Universal L1/R1 Abort, Precision DR4B PID & Drive Moves)
// =====================================================================

// Millimeter-precision DR4B PID position controller with anti-windup integral
// (eliminates gravity/rubber-band sag) and strict settle confirmation.
// Immediately aborts on L1/R1 so manual lift smoothly takes over with zero jolt.
MoveResult moveDr4bPrecision(double targetDegrees,
                             double maxUpPct,
                             double maxDownPct,
                             double toleranceDeg,
                             int    settleMs,
                             int    timeoutMs) {
    targetDegrees = clampPercent(targetDegrees, 0.0, DR4B_MAX_LIMIT_DEG);

    const double startTimeMs = Brain.Timer.time(msec);
    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;

    double prevPos          = getDr4bPositionDeg();
    double lastStallPos     = prevPos;
    double lastStallCheckMs = startTimeMs;
    double integralTerm     = 0.0;
    int    settledMs        = 0;

    while (true) {
        if (!canRunDriverControl()) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::cancelled;
        }

        // Universal macro abort: L1 or R1 immediately hands control back smoothly
        if (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing()) {
            return MoveResult::cancelled;
        }

        if (!dr4bDevicesInstalled()) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            return MoveResult::deviceDisconnected;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = getDr4bPositionDeg();
        const double error      = targetDegrees - currentPos;
        const double absError   = (error < 0.0) ? -error : error;
        const double posDelta   = currentPos - prevPos;
        const double absDelta   = (posDelta < 0.0) ? -posDelta : posDelta;
        const double velDegSec  = posDelta / dtSec;
        const double absVel     = (velDegSec < 0.0) ? -velDegSec : velDegSec;

        // Strict settle check: must hold inside +/-toleranceDeg with near-zero velocity
        if (absError <= toleranceDeg && absDelta <= 0.5) {
            currentDr4bCmdPct = 0.0;
            if (!dr4bIsHolding) {
                stopDr4b(DR4B_STOP_MODE);
            }
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= settleMs) {
                return MoveResult::reachedTarget;
            }
            prevPos = currentPos;
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }
        settledMs = 0;

        // Stall guard (only after spin-up grace and when still noticeably away from target)
        if (nowMs - startTimeMs < DR4B_PREC_STALL_GRACE_MS) {
            lastStallPos     = currentPos;
            lastStallCheckMs = nowMs;
        } else if (nowMs - lastStallCheckMs >= DR4B_PREC_STALL_TIME_MS) {
            const double moved    = currentPos - lastStallPos;
            const double movedAbs = (moved < 0.0) ? -moved : moved;

            if (absError > toleranceDeg * 2.0 && movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                currentDr4bCmdPct = 0.0;
                stopDr4b(DR4B_STOP_MODE);
                if (targetDegrees <= 0.1 && currentPos <= 20.0) {
                    return MoveResult::reachedTarget;
                }
                return MoveResult::timedOut;
            }

            lastStallPos     = currentPos;
            lastStallCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(DR4B_STOP_MODE);
            return MoveResult::timedOut;
        }

        // PID with anti-windup integral zone (cancels gravity / rubber-band sag)
        const double pTerm = error * DR4B_PREC_KP;
        if (absError <= DR4B_PREC_INTEGRAL_ZONE) {
            integralTerm = clampPercent(integralTerm + error * DR4B_PREC_KI * dtSec,
                                        -DR4B_PREC_INTEGRAL_MAX_PCT,
                                        DR4B_PREC_INTEGRAL_MAX_PCT);
        } else {
            integralTerm = 0.0;
        }
        const double dTerm = -velDegSec * DR4B_PREC_KD;

        double desiredSigned = pTerm + integralTerm + dTerm;

        // Gentle stiction floor only when nearly stopped outside tolerance
        const double desiredAbs = (desiredSigned < 0.0) ? -desiredSigned : desiredSigned;
        if (absError > toleranceDeg && absVel < 5.0 && desiredAbs < DR4B_PREC_MIN_SPEED_PCT) {
            desiredSigned = (error > 0.0) ? DR4B_PREC_MIN_SPEED_PCT : -DR4B_PREC_MIN_SPEED_PCT;
        }

        desiredSigned = clampPercent(desiredSigned, -maxDownPct, maxUpPct);
        updateDr4bSmoothOutput(desiredSigned, dtSec);

        prevPos = currentPos;
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

double getDriveSidePositionDeg(motor &m1, motor &m2) {
    double sum = 0.0;
    int    cnt = 0;
    if (m1.installed()) { sum += m1.position(degrees); cnt++; }
    if (m2.installed()) { sum += m2.position(degrees); cnt++; }
    return (cnt > 0) ? (sum / cnt) : 0.0;
}

double driveInchesToMotorDeg(double inches) {
    const double wheelCircumferenceIn = 3.14159265 * DRIVE_WHEEL_DIAMETER_IN;
    return (inches / wheelCircumferenceIn) * 360.0 * DRIVE_GEAR_RATIO;
}

void stopAllDriveMotors(brakeType mode) {
    leftAxle2.stop(mode);
    leftAxle3.stop(mode);
    rightAxle2.stop(mode);
    rightAxle3.stop(mode);
}

void restoreDriveCoastMode() {
    configureDriveMotor(leftAxle2);
    configureDriveMotor(leftAxle3);
    configureDriveMotor(rightAxle2);
    configureDriveMotor(rightAxle3);
    stopAllDriveMotors(vex::coast);
    currentLeftDrivePct  = 0.0;
    currentRightDrivePct = 0.0;
}

// Smooth, straight-trimmed encoder drive for macros (forward > 0, reverse < 0).
// - When enableContactHold is false: gently decelerates to land accurately on distanceInches.
// - When enableContactHold is true: drives steadily into the bar until distanceInches OR
//   contact/stall is detected, then holds steady forward push for contactHoldMs.
// Immediately aborts on L1/R1 and restores normal coast drive control.
MoveResult driveMacroDistance(double distanceInches,
                              double speedPct,
                              double accelPctPerSec,
                              int    timeoutMs,
                              bool   enableContactHold,
                              int    contactHoldMs) {
    if (isMacroAbortRequested()) {
        return MoveResult::cancelled;
    }

    driveIsMacroActive   = true;
    currentLeftDrivePct  = 0.0;
    currentRightDrivePct = 0.0;

    const double dirSign       = (distanceInches >= 0.0) ? 1.0 : -1.0;
    const double absInches     = (distanceInches < 0.0) ? -distanceInches : distanceInches;
    const double targetDeg     = driveInchesToMotorDeg(absInches);
    const double dtSec         = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double accelStep     = accelPctPerSec * dtSec;
    const double startLeftDeg  = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double startRightDeg = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    const double startTimeMs   = Brain.Timer.time(msec);

    double cmdMag           = 0.0;
    double lastStallAvgDeg  = 0.0;
    double lastStallCheckMs = startTimeMs;
    bool   contactDetected  = false;
    bool   timedOut         = false;

    while (true) {
        if (isMacroAbortRequested()) {
            restoreDriveCoastMode();
            driveIsMacroActive = false;
            return MoveResult::cancelled;
        }

        const double nowMs         = Brain.Timer.time(msec);
        const double leftTraveled  = (getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg) * dirSign;
        const double rightTraveled = (getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg) * dirSign;
        const double avgTraveled   = (leftTraveled + rightTraveled) / 2.0;
        const double remainingDeg  = targetDeg - avgTraveled;

        if (remainingDeg <= 1.5) {
            break;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            timedOut = true;
            break;
        }

        // Bar-contact / wheel-stall detection for push macros
        if (enableContactHold) {
            if (nowMs - startTimeMs < MACRO_PUSH_STALL_GRACE_MS) {
                lastStallAvgDeg  = avgTraveled;
                lastStallCheckMs = nowMs;
            } else if (nowMs - lastStallCheckMs >= MACRO_PUSH_STALL_WINDOW_MS) {
                const double moved    = avgTraveled - lastStallAvgDeg;
                const double movedAbs = (moved < 0.0) ? -moved : moved;
                if (movedAbs < MACRO_PUSH_STALL_DEG) {
                    contactDetected = true;
                    break;
                }
                lastStallAvgDeg  = avgTraveled;
                lastStallCheckMs = nowMs;
            }
        }

        double desiredMag = speedPct;
        if (!enableContactHold && remainingDeg < 40.0) {
            desiredMag = clampPercent(remainingDeg * 0.9, 12.0, speedPct);
        }

        cmdMag = slewToward(cmdMag, desiredMag, accelStep);

        const double headingErr = leftTraveled - rightTraveled;
        const double trim       = clampPercent(headingErr * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
        const double leftOut    = dirSign * clampPercent(cmdMag - trim, 0.0, 100.0);
        const double rightOut   = dirSign * clampPercent(cmdMag + trim, 0.0, 100.0);

        driveSide(leftAxle2,  leftAxle3,  leftOut);
        driveSide(rightAxle2, rightAxle3, rightOut);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    // Optional post-contact push hold: equal left/right drive squares robot flush against bar
    if (contactDetected && contactHoldMs > 0) {
        const double pushStartMs = Brain.Timer.time(msec);
        const double pushOut     = dirSign * speedPct;
        driveSide(leftAxle2,  leftAxle3,  pushOut);
        driveSide(rightAxle2, rightAxle3, pushOut);

        while (Brain.Timer.time(msec) - pushStartMs < contactHoldMs) {
            if (isMacroAbortRequested()) {
                restoreDriveCoastMode();
                driveIsMacroActive = false;
                return MoveResult::cancelled;
            }
            wait(CONTROL_LOOP_DELAY_MS, msec);
        }
    }

    // Brief brake pulse to kill momentum cleanly (still abortable on L1/R1), then restore coast
    stopAllDriveMotors(vex::brake);
    const double brakeStartMs = Brain.Timer.time(msec);
    while (Brain.Timer.time(msec) - brakeStartMs < 50.0) {
        if (isMacroAbortRequested()) {
            break;
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    restoreDriveCoastMode();
    driveIsMacroActive = false;
    return timedOut ? MoveResult::timedOut : MoveResult::reachedTarget;
}

void updateClawClosedDisplay() {
    if (clawInThermalCooldown) {
        showControllerLine(2, "Claw: COOL HOLD");
    } else {
        Controller1.Screen.clearLine(2);
        Controller1.Screen.setCursor(2, 1);
        Controller1.Screen.print("Claw: GRIP @ %.0fd", getClawPositionDeg());
    }
}

// Steps 2 & 3 of Macro 1 (XX): tiny relative DR4B lift -> short straight reverse
void runXXPostCloseSequence() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 2: Lift DR4B slightly (~0.5-1 in relative to current position)
    dr4bIsMoving = true;
    const double liftTargetDeg =
        clampPercent(getDr4bPositionDeg() + MACRO_XX_LIFT_DELTA_DEG, 0.0, DR4B_MAX_LIMIT_DEG);
    showControllerLine(1, "MACRO XX: LIFT");

    const MoveResult liftRes = moveDr4bPrecision(liftTargetDeg,
                                                 MACRO_XX_LIFT_SPEED_PCT,
                                                 DR4B_PREC_MAX_DOWN_PCT,
                                                 DR4B_PREC_TOLERANCE_DEG,
                                                 DR4B_PREC_SETTLE_MS,
                                                 DR4B_PREC_TIMEOUT_MS);
    if (liftRes != MoveResult::reachedTarget) {
        dr4bIsMoving = false;
        if (liftRes == MoveResult::cancelled) {
            if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        } else if (liftRes == MoveResult::deviceDisconnected) {
            showControllerLine(1, "DR4B: DEVICE ERR");
            Controller1.rumble("---");
        } else if (canRunDriverControl()) {
            showControllerLine(1, "MACRO XX: TMOUT");
        }
        return;
    }

    if (isMacroAbortRequested()) {
        dr4bIsMoving = false;
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 3: Back up slightly while holding DR4B steady at the lifted height
    showControllerLine(1, "MACRO XX: BACK");
    const MoveResult driveRes = driveMacroDistance(-MACRO_XX_BACKUP_INCHES,
                                                   MACRO_XX_BACKUP_SPEED_PCT,
                                                   MACRO_XX_BACKUP_ACCEL_PPS,
                                                   MACRO_XX_BACKUP_TIMEOUT_MS,
                                                   false,
                                                   0);
    dr4bIsMoving = false;

    if (driveRes == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (driveRes == MoveResult::reachedTarget) {
        showControllerLine(1, "MACRO XX: DONE");
    } else if (canRunDriverControl()) {
        showControllerLine(1, "MACRO XX: TMOUT");
    }
}

// Handles normal single-click X claw toggle AND zero-delay double-click X macro upgrade
void runClawToggleOrXX() {
    if (!canRunDriverControl() || clawIsMoving) {
        xxUpgradeRequested = false;
        macroIsRunning     = false;
        return;
    }

    clawIsMoving = true;
    const bool movingToClosed = clawState.isAtFirst();
    clawClosingInProgress     = movingToClosed;

    showControllerLine(2, movingToClosed ? "Claw: GRIPPING..." : "Claw: OPENING...");

    MoveResult result;
    if (movingToClosed) {
        result = closeClawOnAnyObject();
    } else {
        result = openClawAdaptive();
    }

    clawClosingInProgress = false;

    if (result == MoveResult::reachedTarget) {
        clawState.markMoveSucceeded();
        if (clawState.isAtFirst()) {
            showControllerLine(2, "Claw: OPEN (0d)");
        } else {
            updateClawClosedDisplay();
        }
    } else if (result == MoveResult::cancelled) {
        if (macroIsRunning && canRunDriverControl()) {
            showControllerLine(1, "MACRO: ABORTED");
            showControllerLine(2, clawState.isAtFirst() ? "Claw: OPEN (0d)" : "Claw: GRIPPED");
        }
    } else if (result == MoveResult::deviceDisconnected) {
        showControllerLine(2, "Claw: DEVICE ERR");
        Controller1.rumble("---");
    } else {
        showControllerLine(2, "Claw: TIMEOUT");
        Controller1.rumble("--");
    }

    // Release clawIsMoving BEFORE running lift/backup so maintainClawGrip() holds the cone!
    clawIsMoving = false;

    const bool runFollowUp = movingToClosed &&
                             (result == MoveResult::reachedTarget) &&
                             xxUpgradeRequested;
    xxUpgradeRequested = false;

    if (runFollowUp) {
        macroIsRunning = true;
        runXXPostCloseSequence();
    }

    macroIsRunning = false;
}

// Macro 2 (Button A): Ensure claw closed completely -> exact mm DR4B height -> forward bar push
void runBarPushMacro() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 1: Ensure the claw is closed completely before lifting
    if (clawState.isAtFirst()) {
        clawIsMoving = true;
        showControllerLine(1, "MACRO A: CLAW");
        showControllerLine(2, "Claw: CLOSING...");

        const MoveResult clawRes = closeClawOnAnyObject();
        clawIsMoving = false;

        if (clawRes != MoveResult::reachedTarget) {
            if (clawRes == MoveResult::cancelled) {
                if (canRunDriverControl()) {
                    showControllerLine(1, "MACRO: ABORTED");
                    showControllerLine(2, "Claw: OPEN (0d)");
                }
            } else if (clawRes == MoveResult::deviceDisconnected) {
                showControllerLine(2, "Claw: DEVICE ERR");
                Controller1.rumble("---");
            } else if (canRunDriverControl()) {
                showControllerLine(2, "Claw: TIMEOUT");
                Controller1.rumble("--");
            }
            return;
        }

        clawState.markMoveSucceeded();
        updateClawClosedDisplay();
    }

    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 2: Lift/move DR4B to exact set height with millimeter-class PID accuracy
    dr4bIsMoving = true;
    Controller1.Screen.clearLine(1);
    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("MACRO A: ->%.0fd", MACRO_PUSH_TARGET_HEIGHT_DEG);

    const MoveResult liftRes = moveDr4bPrecision(MACRO_PUSH_TARGET_HEIGHT_DEG,
                                                 DR4B_PREC_MAX_UP_PCT,
                                                 DR4B_PREC_MAX_DOWN_PCT,
                                                 DR4B_PREC_TOLERANCE_DEG,
                                                 DR4B_PREC_SETTLE_MS,
                                                 DR4B_PREC_TIMEOUT_MS);
    if (liftRes != MoveResult::reachedTarget) {
        dr4bIsMoving = false;
        if (liftRes == MoveResult::cancelled) {
            if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        } else if (liftRes == MoveResult::deviceDisconnected) {
            showControllerLine(1, "DR4B: DEVICE ERR");
            Controller1.rumble("---");
        } else if (canRunDriverControl()) {
            showControllerLine(1, "MACRO A: H ERR");
            Controller1.rumble("--");
        }
        return;
    }

    if (isMacroAbortRequested()) {
        dr4bIsMoving = false;
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 3: Drive forward smoothly at set speed to push against the bar
    // (DR4B stays rigidly locked in hold at exact target height during push)
    showControllerLine(1, "MACRO A: PUSH");
    const MoveResult pushRes = driveMacroDistance(MACRO_PUSH_DRIVE_INCHES,
                                                  MACRO_PUSH_DRIVE_SPEED_PCT,
                                                  MACRO_PUSH_ACCEL_PPS,
                                                  MACRO_PUSH_TIMEOUT_MS,
                                                  true,
                                                  MACRO_PUSH_CONTACT_HOLD_MS);
    dr4bIsMoving = false;

    if (pushRes == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (pushRes == MoveResult::reachedTarget) {
        Controller1.Screen.clearLine(1);
        Controller1.Screen.setCursor(1, 1);
        Controller1.Screen.print("A DONE @ %.1fd", getDr4bPositionDeg());
    } else if (canRunDriverControl()) {
        showControllerLine(1, "MACRO A: TMOUT");
    }
}

// Non-blocking Button X handler: zero-delay single-click toggle + double-click XX upgrade
void onClawXPressed() {
    if (!canRunDriverControl() || macroIsRunning) return;

    const double nowMs = Brain.Timer.time(msec);

    // Case 1: 2nd X tap while closing (or queued to close) -> zero-delay upgrade to XX macro
    const bool closingOrQueuedToClose =
        clawClosingInProgress ||
        (pendingMacroAction == MacroAction::clawToggle && clawState.isAtFirst());
    if (closingOrQueuedToClose &&
        !dr4bIsMoving &&
        lastClawXPressMs > 0.0 &&
        (nowMs - lastClawXPressMs) <= MACRO_XX_DOUBLE_CLICK_MS) {
        if (!isMacroAbortRequested()) {
            xxUpgradeRequested   = true;
            macroIsRunning       = true;
            lastClawXPressMs     = 0.0;
            lastClawCloseStartMs = 0.0;
            showControllerLine(1, "MACRO XX: ARMED");
        }
        return;
    }

    // Case 2: Claw already finished closing quickly and 2nd X tap arrives inside window
    if (!clawIsMoving &&
        !dr4bIsMoving &&
        pendingMacroAction == MacroAction::none &&
        !clawState.isAtFirst() &&
        lastClawCloseStartMs > 0.0 &&
        (nowMs - lastClawCloseStartMs) <= MACRO_XX_DOUBLE_CLICK_MS) {
        if (!isMacroAbortRequested()) {
            macroIsRunning       = true;
            lastClawCloseStartMs = 0.0;
            lastClawXPressMs     = 0.0;
            pendingMacroAction   = MacroAction::xxLiftAndBackOnly;
        }
        return;
    }

    // Case 3: Normal single-click X (zero latency)
    if (clawIsMoving || pendingMacroAction != MacroAction::none) {
        return;
    }

    lastClawXPressMs     = nowMs;
    lastClawCloseStartMs = clawState.isAtFirst() ? nowMs : 0.0;
    pendingMacroAction   = MacroAction::clawToggle;
}

// Non-blocking Button A handler: queues Macro 2 (Precision Bar-Push)
void onPushMacroAPressed() {
    if (!canRunDriverControl() || isMacroAbortRequested()) return;
    if (macroIsRunning || clawIsMoving || dr4bIsMoving || pendingMacroAction != MacroAction::none) {
        return;
    }
    macroIsRunning     = true;
    pendingMacroAction = MacroAction::barPush;
}

// Single persistent VEXos worker task: executes claw toggles and macros sequentially
// with zero callback blocking and zero risk of overlapping tasks.
int macroWorkerTask() {
    while (true) {
        if (!canRunDriverControl()) {
            pendingMacroAction = MacroAction::none;
            wait(20, msec);
            continue;
        }

        const MacroAction action = pendingMacroAction;
        if (action == MacroAction::none) {
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }

        pendingMacroAction = MacroAction::none;

        if (action == MacroAction::clawToggle) {
            runClawToggleOrXX();
        } else if (action == MacroAction::xxLiftAndBackOnly) {
            macroIsRunning = true;
            runXXPostCloseSequence();
            macroIsRunning = false;
        } else if (action == MacroAction::barPush) {
            macroIsRunning = true;
            runBarPushMacro();
            macroIsRunning = false;
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return 0;
}

// =====================================================================
// Robot-Wide Motor Overheat Monitoring (All 8 Motors)
// =====================================================================

struct MotorThermalEntry {
    const char *label;
    motor      *dev;
};

struct ThermalSnapshot {
    double      hottestTempC;
    const char *hottestLabel;
    int         warnCount;
    int         alertLevel; // 0 = OK, 1 = WARM (>= 48C), 2 = HOT (>= 54C)
};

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

// =====================================================================
// Brain Screen Dashboard: Team 43093 WARRIOR BOTS (Blue & White Theme)
// =====================================================================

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
        const bool escalated = (snap.alertLevel > lastCtrlAlertLevel);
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
    const double clawDeg = getClawPositionDeg();
    const double turnDeg = RotationMotor.position(degrees);
    const double dr4bAvg = getDr4bPositionDeg();
    const double dr4bL   = Dr4bLeftMotor.position(degrees);
    const double dr4bR   = Dr4bRightMotor.position(degrees);

    const ThermalSnapshot thermal = scanAllMotorTemps();
    updateThermalAlerts(thermal);

    const char *clawLabel = clawState.isAtFirst()
                                ? "OPEN"
                                : (clawInThermalCooldown ? "COOL" : "GRIP");

    // --- Left Card: Live Subsystem Readouts ---
    Brain.Screen.setFont(fontType::mono20);
    Brain.Screen.setFillColor("#102C64");
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(18, 102, true, "CLAW : %6.1f deg [%s]",
                         clawDeg, clawLabel);
    Brain.Screen.printAt(18, 130, true, "WRIST: %6.1f deg       ",
                         turnDeg);
    Brain.Screen.printAt(18, 158, true, "DR4B : %6.1f deg [MAN] ",
                         dr4bAvg);
    Brain.Screen.printAt(18, 186, true, "L / R: %5.0f / %5.0f deg",
                         dr4bL, dr4bR);

    if (thermal.alertLevel == 2) {
        Brain.Screen.setPenColor("#F87171"); // Bright red text when hot
    } else if (thermal.alertLevel == 1) {
        Brain.Screen.setPenColor("#FBBF24"); // Bright amber text when warm
    } else {
        Brain.Screen.setPenColor("#FFFFFF");
    }
    Brain.Screen.printAt(18, 214, true, "HOME:%-4s  MAX:%3.0fC   ",
                         dr4bHomed ? "OK" : "WAIT", thermal.hottestTempC);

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
    Brain.Screen.printAt(275, 214, true, "S:%3d%% CAP:%3.0f%%  ",
                         driveSpeedPercent, getAntiTipDriveMultiplier(dr4bAvg) * 100.0);
}

bool allDevicesInstalled() {
    return ClawMotor.installed() &&
           RotationMotor.installed() &&
           dr4bDevicesInstalled();
}

void showMissingDevices() {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 25,  "DEVICE ERROR - check ports:");
    Brain.Screen.printAt(10, 55,  false, "P1  claw motor:  %s",
                         ClawMotor.installed()      ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 80,  false, "P10 turn motor:  %s",
                         RotationMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 105, false, "P16 DR4B left:   %s",
                         Dr4bLeftMotor.installed()  ? "OK" : "MISSING");
    Brain.Screen.printAt(10, 130, false, "P6  DR4B right:  %s",
                         Dr4bRightMotor.installed() ? "OK" : "MISSING");

    Controller1.Screen.clearScreen();
    showControllerLine(1, "DEVICE ERROR");
    showControllerLine(2, "Check P1/10");
    showControllerLine(3, "and P16/6 DR4B");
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
    ClawMotor.setStopping(TARGET_STOP_MODE);
    RotationMotor.setStopping(brake);
    Dr4bLeftMotor.setStopping(DR4B_STOP_MODE);
    Dr4bRightMotor.setStopping(DR4B_STOP_MODE);
    ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    RotationMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);

    // 3. Verify connected devices and zero encoders (no motor motion while disabled)
    if (!allDevicesInstalled()) {
        devicesReadyOnBoot = false;
        showMissingDevices();
    } else {
        devicesReadyOnBoot = true;
        ClawMotor.setPosition(
            initialSensorPosition(CLAW_OPEN_TARGET_DEG,
                                  CLAW_MAX_CLOSE_DEG,
                                  CLAW_STARTS_OPEN),
            degrees);
        RotationMotor.setPosition(
            initialSensorPosition(ROTATION_HOME_TARGET_DEG,
                                  ROTATION_TURNED_TARGET_DEG,
                                  ROTATION_STARTS_HOME),
            degrees);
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
    clawIsMoving          = false;
    rotationIsMoving      = false;
    dr4bIsMoving          = false;
    dr4bIsHolding         = false;
    currentLeftDrivePct   = 0.0;
    currentRightDrivePct  = 0.0;
    currentRotationCmdPct = 0.0;
    currentDr4bCmdPct     = 0.0;
    resetClawGripState();
    resetMacroState();
    restoreDriveCoastMode();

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
    // Clear any movement locks and ramp states left over if previously disabled mid-move
    clawIsMoving          = false;
    rotationIsMoving      = false;
    dr4bIsMoving          = false;
    dr4bIsHolding         = false;
    currentLeftDrivePct   = 0.0;
    currentRightDrivePct  = 0.0;
    currentRotationCmdPct = 0.0;
    currentDr4bCmdPct     = 0.0;
    resetClawGripState();
    resetMacroState();
    restoreDriveCoastMode();
    lastCtrlAlertLevel    = 0;
    lastCtrlAlertLabel    = "";
    lastCtrlAlertTempInt  = -1;

    // Brief settle so Smart Port motors and encoders are fully initialized on boot
    wait(50, msec);

    Controller1.Screen.clearScreen();

    // Auto-home DR4B all the way down to physical bottom stop bar once Driver Control starts
    // (Pressing R1 or L1 immediately cancels homing so driver always has priority)
    if (!dr4bHomed && dr4bDevicesInstalled()) {
        homeDr4bAtStartup();
    } else {
        showControllerLine(1, "DR4B: READY");
    }

    showControllerLine(2, clawState.isAtFirst() ? "Claw: OPEN (0d)" : "Claw: GRIPPED");
    updateSpeedDisplay();

    const double loopDtSec = 0.02; // 20 ms loop tick

    // Master Driver Control Loop
    while (true) {
        const double dr4bPosDeg = getDr4bPositionDeg();

        // --- Anti-Tip Height-Aware Drivetrain Logic ---
        // Yields cleanly while a macro is driving the wheels (L1/R1 aborts any macro instantly)
        if (!driveIsMacroActive) {
            const double userScaleFactor  = driveSpeedPercent / 100.0;
            const double antiTipSpeedMult = getAntiTipDriveMultiplier(dr4bPosDeg);
            const double effectiveScale   = userScaleFactor * antiTipSpeedMult;

            const double targetLeft  = applyDeadband(Controller1.Axis3.value()) * effectiveScale;
            const double targetRight = applyDeadband(Controller1.Axis2.value()) * effectiveScale;

            const double baseSlewStep  = getAntiTipDriveSlewRate(dr4bPosDeg) * loopDtSec;
            const double brakeSlewStep = baseSlewStep * DRIVE_BRAKE_SLEW_MULTIPLIER;

            const bool leftSlowing  = (currentLeftDrivePct * targetLeft <= 0.0) ||
                                      ((targetLeft < 0.0 ? -targetLeft : targetLeft) <
                                       (currentLeftDrivePct < 0.0 ? -currentLeftDrivePct : currentLeftDrivePct));
            const bool rightSlowing = (currentRightDrivePct * targetRight <= 0.0) ||
                                      ((targetRight < 0.0 ? -targetRight : targetRight) <
                                       (currentRightDrivePct < 0.0 ? -currentRightDrivePct : currentRightDrivePct));

            currentLeftDrivePct  = slewToward(currentLeftDrivePct,  targetLeft,  leftSlowing  ? brakeSlewStep : baseSlewStep);
            currentRightDrivePct = slewToward(currentRightDrivePct, targetRight, rightSlowing ? brakeSlewStep : baseSlewStep);

            driveSide(leftAxle2, leftAxle3, currentLeftDrivePct);
            driveSide(rightAxle2, rightAxle3, currentRightDrivePct);
        }

        // --- Firm Low-Heat Active Claw Grip Maintenance ---
        maintainClawGrip();

        // --- Smooth Manual Wrist/Claw Rotation Logic (Left / Right) ---
        if (!rotationIsMoving) {
            const bool leftPressed  = ROTATION_LEFT_BUTTON.pressing();
            const bool rightPressed = ROTATION_RIGHT_BUTTON.pressing();
            double targetRotationPct = 0.0;

            if (leftPressed && !rightPressed) {
                targetRotationPct = -ROTATION_MANUAL_SPEED_PERCENT;
            } else if (rightPressed && !leftPressed) {
                targetRotationPct = ROTATION_MANUAL_SPEED_PERCENT;
            }

            updateRotationSmoothOutput(targetRotationPct, loopDtSec);
        } else {
            currentRotationCmdPct = 0.0;
        }

        // --- Smooth Anti-Jolt Manual DR4B Lift Logic (Hold R1 = Up, Hold L1 = Down) ---
        if (!dr4bIsMoving) {
            const bool upPressed   = DR4B_UP_BUTTON.pressing();
            const bool downPressed = DR4B_DOWN_BUTTON.pressing();
            double targetDr4bPct   = 0.0;

            if (upPressed && !downPressed && dr4bPosDeg < DR4B_MAX_LIMIT_DEG) {
                double upSpeed = DR4B_MANUAL_UP_SPEED_PERCENT;
                const double distToTop = DR4B_MAX_LIMIT_DEG - dr4bPosDeg;
                if (distToTop < DR4B_SOFT_LIMIT_ZONE_DEG) {
                    const double ratio = clampPercent(distToTop / DR4B_SOFT_LIMIT_ZONE_DEG, 0.0, 1.0);
                    upSpeed = DR4B_SOFT_ZONE_MIN_SPEED_PCT +
                              ratio * (DR4B_MANUAL_UP_SPEED_PERCENT - DR4B_SOFT_ZONE_MIN_SPEED_PCT);
                }
                targetDr4bPct = upSpeed;
            } else if (downPressed && !upPressed) {
                double downSpeed = DR4B_MANUAL_DOWN_SPEED_PERCENT;
                if (dr4bPosDeg < DR4B_SOFT_LIMIT_ZONE_DEG) {
                    const double ratio = clampPercent(dr4bPosDeg / DR4B_SOFT_LIMIT_ZONE_DEG, 0.0, 1.0);
                    downSpeed = DR4B_SOFT_ZONE_MIN_SPEED_PCT +
                                ratio * (DR4B_MANUAL_DOWN_SPEED_PERCENT - DR4B_SOFT_ZONE_MIN_SPEED_PCT);
                }
                targetDr4bPct = -downSpeed;
            }

            updateDr4bSmoothOutput(targetDr4bPct, loopDtSec);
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
    CLAW_TOGGLE_BUTTON.pressed(onClawXPressed);
    MACRO_PUSH_BUTTON.pressed(onPushMacroAPressed);
    ROTATION_TOGGLE_BUTTON.pressed(toggleRotation);
    ROTATION_HOME_BUTTON.pressed(rotateToHome);
    SPEED_FAST_BUTTON.pressed(setDriveSpeedFast);
    SPEED_SLOW_BUTTON.pressed(setDriveSpeedSlow);
    // DR4B_STEP_UP_BUTTON.pressed(stepDr4bHeightUp);     // Commented out - manual DR4B only
    // DR4B_STEP_DOWN_BUTTON.pressed(stepDr4bHeightDown); // Commented out - manual DR4B only

    // Launch single persistent worker task for claw toggles and macros
    vex::task macroTask(macroWorkerTask);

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