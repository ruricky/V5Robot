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
/*      Up / Down      : Drive Speed Level 1-10 (10% - 100%)                  */
/*      R2 / L2        : Quick Speed Presets Lvl 7 (70%) / Lvl 4 (40%)        */
/*      R1 / L1 (hold) : Manual DR4B Lift Up / Down (also ABORTS any macro!)  */
/*      X              : Toggle Adaptive Claw Open / Grip                     */
/*      X (double-tap) : Macro 1 - Close Claw -> Instant Lift + Back Up       */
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

// Returns true only during an active Autonomous period
bool canRunAutonomous() {
    return Competition.isEnabled() && Competition.isAutonomous();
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

// Drivetrain speed selection: Up/Down = Levels 1-10 (10%-100%), R2/L2 = quick presets (70%/40%)
const controller::button &SPEED_UP_BUTTON          = Controller1.ButtonUp;
const controller::button &SPEED_DOWN_BUTTON        = Controller1.ButtonDown;
const controller::button &SPEED_FAST_BUTTON        = Controller1.ButtonR2;
const controller::button &SPEED_SLOW_BUTTON        = Controller1.ButtonL2;
const int                 DRIVE_FAST_SPEED_LEVEL   = 7; // 70%
const int                 DRIVE_SLOW_SPEED_LEVEL   = 4; // 40%

int speedLevel        = DRIVE_FAST_SPEED_LEVEL; // 1 = 10%, 2 = 20%, ..., 10 = 100%
int driveSpeedPercent = speedLevel * 10;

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
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("Spd: Lvl %2d (%3d%%) ", speedLevel, driveSpeedPercent);
}

void increaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel < 10) {
        speedLevel++;
        driveSpeedPercent = speedLevel * 10;
        updateSpeedDisplay();
    }
}

void decreaseSpeed() {
    if (!canRunDriverControl()) return;
    if (speedLevel > 1) {
        speedLevel--;
        driveSpeedPercent = speedLevel * 10;
        updateSpeedDisplay();
    }
}

void setDriveSpeedFast() {
    if (!canRunDriverControl()) return;
    speedLevel        = DRIVE_FAST_SPEED_LEVEL;
    driveSpeedPercent = speedLevel * 10;
    updateSpeedDisplay();
}

void setDriveSpeedSlow() {
    if (!canRunDriverControl()) return;
    speedLevel        = DRIVE_SLOW_SPEED_LEVEL;
    driveSpeedPercent = speedLevel * 10;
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

// ---- Claw tuning, 5.5W cool-lock grip & thermal protection ----
const double CLAW_OPEN_SPEED_PERCENT      = 65.0;  // Opening speed
const double CLAW_CLOSE_SPEED_PERCENT     = 75.0;  // Firm closing speed so jaws seat solidly onto cones
const int    CLAW_CLOSE_TORQUE_PCT        = 70;    // Caps impact current spikes on the 5.5W motor
const int    CLAW_OPEN_TORQUE_PCT         = 65;    // Gentle torque when hitting physical open stop
const double CLAW_GRIP_STALL_DEG          = 2.5;   // Jaws considered contacted if < 2.5 deg movement in window
const int    CLAW_GRIP_DETECT_MS          = 80;    // Fast contact confirmation window after spin-up
const int    CLAW_SPINUP_GRACE_MS         = 140;   // Initial spin-up time so motor always starts moving
const int    CLAW_CLOSE_TIMEOUT_MS        = 1500;  // Dedicated safety timeout so claw close never hangs

// Stage 1: Short efficient cinch pulse right after contact to seat cone & remove gear backlash
const double CLAW_CINCH_VOLTS             = 6.0;   // Near-peak 5.5W torque without excess stall heat
const double CLAW_WARM_CINCH_VOLTS        = 4.8;   // Reduced cinch voltage if claw motor is warm
const int    CLAW_CINCH_TORQUE_PCT        = 75;    // Firm clamp while staying below 100% stall current
const int    CLAW_CINCH_TIME_MS           = 90;    // Short crisp pulse so 5.5W motor stays cool
const int    CLAW_SETTLE_TIME_MS          = 40;    // Brief relax so gear windup settles before locking hold

// Stage 2: Brief light preload -> immediate V5 position-hold lock + on-demand slip recovery
const double CLAW_HOLD_SQUEEZE_VOLTS      = 1.6;   // Very light 250ms transition preload (~20% of old stall heat)
const double CLAW_WARM_SQUEEZE_VOLTS      = 1.2;   // Even lighter transition preload when warm
const int    CLAW_ACTIVE_HOLD_MAX_MS      = 250;   // Lock into cool V5 stop(hold) after 0.25s instead of stalling nonstop
const double CLAW_RECINCH_SLIP_DEG        = 2.5;   // Auto re-cinch if a bump pries jaws open > 2.5 deg
const double CLAW_RECINCH_VOLTS           = 5.5;   // Short recovery clamp voltage during a bump
const double CLAW_WARM_RECINCH_VOLTS      = 4.5;   // Reduced recovery clamp voltage if warm
const int    CLAW_RECINCH_TORQUE_PCT      = 70;    // Torque cap during bump recovery pulse
const int    CLAW_RECINCH_MAX_MS          = 110;   // Short bump re-cinch pulse, then immediately re-locks hold
const int    CLAW_RECINCH_COOLDOWN_MS     = 1200;  // Minimum gap between bump re-cinch pulses
const int    CLAW_PASSIVE_HOLD_TORQUE_PCT = 55;    // Cool V5 hold torque (firm lock, ~70-85% less heat)
const int    CLAW_WARM_HOLD_TORQUE_PCT    = 45;    // Reduced V5 hold torque when warm
const int    CLAW_EMPTY_HOLD_TORQUE_PCT   = 35;    // Light hold torque when closed empty
const int    CLAW_HOT_HOLD_TORQUE_PCT     = 45;    // Safe passive hold torque if claw motor gets hot

// Claw-specific thermal thresholds (tuned for 5.5W motor — stays well below VEX's 55C throttle)
const double CLAW_TEMP_WARM_C             = 38.0;  // Step down cinch voltage & hold torque early
const double CLAW_TEMP_HOT_C              = 45.0;  // Cut active pulses completely and stay in cool hold
const double CLAW_TEMP_RESUME_C           = 40.0;  // Hysteresis before re-enabling active pulses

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
const bool   DR4B_AUTO_HOME_AT_STARTUP  = false; // Disabled so match/driver starts immediately with zero delay
const double DR4B_HOMING_SPEED_PERCENT  = 30.0; // Smooth downward speed to reach bottom stop bar
const int    DR4B_HOMING_TORQUE_PERCENT = 75;   // Strong enough to overcome fresh rubber bands evenly
const int    DR4B_HOMING_GRACE_MS       = 350;  // Spin-up grace period before checking for stop bar
const int    DR4B_HOMING_STALL_TIME_MS  = 250;  // Both motors must stay stopped this long to confirm stop bar
const double DR4B_HOMING_STALL_DEG      = 1.5;  // Max deg movement considered stopped against stop bar
const int    DR4B_HOMING_TIMEOUT_MS     = 8000; // Plenty of time even when starting from full height

// ---- DR4B tuning (strong, smooth anti-jolt motion) ----
const double    DR4B_SYNC_KP                   = 0.20;
const double    DR4B_MANUAL_UP_SPEED_PERCENT   = 75.0;  // Strong, smooth manual up speed
const double    DR4B_MANUAL_DOWN_SPEED_PERCENT = 40.0;  // Controlled manual down speed
const double    DR4B_ACCEL_RATE_PCT_PER_SEC    = 260.0; // Responsive anti-jolt ramp (~0.29s 0->75%)
const double    DR4B_DECEL_RATE_PCT_PER_SEC    = 280.0; // Crisp stop cushion (~0.27s 75%->0)
const double    DR4B_SOFT_LIMIT_ZONE_DEG       = 70.0;  // Slows gently near top ceiling & bottom stop bar
const double    DR4B_SOFT_ZONE_MIN_SPEED_PCT   = 24.0;  // Strong enough to never struggle inside soft zone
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
const int MACRO_XX_DOUBLE_CLICK_MS          = 450; // Max ms between 1st & 2nd X tap

// ---- Drivetrain Geometry (4.0" wheels, direct 1:1 motor-to-wheel axles) ----
const double DRIVE_WHEEL_DIAMETER_IN = 4.0;  // Wheel diameter in inches
const double DRIVE_GEAR_RATIO        = 1.0;  // Motor revs per 1 wheel rev (direct drive = 1.0)
const double MACRO_DRIVE_STRAIGHT_KP = 0.25; // Keeps left & right sides driving straight

// ---- Macro 1: Double-Click X (Close Claw -> Instant Simultaneous Lift + Back-Up) ----
const double MACRO_XX_LIFT_DELTA_DEG     = 55.0;  // How far UP the DR4B lifts (clear lift; tune up/down)
const double MACRO_XX_LIFT_SPEED_PCT     = 65.0;  // Strong upward speed so lift never struggles (%)
const double MACRO_XX_LIFT_TOLERANCE_DEG = 3.0;   // One-way hop completion tolerance (deg)
const int    MACRO_XX_LIFT_TIMEOUT_MS    = 1200;  // Safety timeout for short hop
const double MACRO_XX_BACKUP_INCHES      = 2.5;   // How far BACK the robot drives (inches)
const double MACRO_XX_BACKUP_SPEED_PCT   = 45.0;  // Crisp reverse drive speed (%)
const double MACRO_XX_BACKUP_ACCEL_PPS   = 360.0; // Brisk, smooth reverse ramp (% per sec)
const int    MACRO_XX_BACKUP_TIMEOUT_MS  = 1200;  // Safety timeout if blocked behind robot

// ---- Macro 2: Button A (Close Claw -> Exact DR4B Height -> Forward Bar-Push) ----
// Tip for height tuning: jog DR4B with R1/L1 right to the height you want, read
// "DR4B : xxx.x deg" off the Brain screen, and type that exact number below!
const double MACRO_PUSH_TARGET_HEIGHT_DEG = 250.0; // Exact absolute DR4B target height (+10 deg above original 240)
const double MACRO_PUSH_DRIVE_SPEED_PCT   = 62.0;  // Smooth forward push speed (%)
const double MACRO_PUSH_DRIVE_INCHES      = 18.0;  // Max forward travel distance (inches)
const double MACRO_PUSH_ACCEL_PPS         = 300.0; // Smooth ramp so raised DR4B won't tip
const int    MACRO_PUSH_CONTACT_HOLD_MS   = 250;   // Extra ms to push after contacting the bar
const int    MACRO_PUSH_STALL_GRACE_MS    = 250;   // Spin-up grace before checking bar contact
const double MACRO_PUSH_STALL_DEG         = 2.0;   // Wheel deg movement threshold for bar contact
const int    MACRO_PUSH_STALL_WINDOW_MS   = 100;   // Contact confirmation window (ms)
const int    MACRO_PUSH_TIMEOUT_MS        = 2500;  // Hard safety timeout for forward push

// ---- Precision DR4B PID Tuning (Strong, Fast, Zero-Struggle Positioning) ----
const double DR4B_PREC_KP                 = 1.50;  // Crisp proportional gain (strong even on small hops)
const double DR4B_PREC_KI                 = 0.40;  // Light integral trims residual gravity/load sag
const double DR4B_PREC_KD                 = 0.025; // Filtered derivative damping prevents overshoot
const double DR4B_PREC_UP_FF_PCT          = 16.0;  // Upward gravity + friction feedforward (%)
const double DR4B_PREC_INTEGRAL_ZONE      = 15.0;  // Only integrate near target when moving slowly
const double DR4B_PREC_INTEGRAL_MAX_PCT   = 10.0;  // Anti-windup cap (%)
const double DR4B_PREC_MIN_UP_PCT         = 24.0;  // Minimum upward floor so motors never stutter/struggle
const double DR4B_PREC_MIN_DOWN_PCT       = 14.0;  // Controlled minimum downward speed (%)
const double DR4B_PREC_MAX_UP_PCT         = 75.0;  // Strong upward speed during precision lift (%)
const double DR4B_PREC_MAX_DOWN_PCT       = 42.0;  // Controlled downward speed during precision move (%)
const double DR4B_MACRO_ACCEL_PCT_PER_SEC = 380.0; // Smooth acceleration ramp on takeoff (no decel lag)
const double DR4B_PREC_TOLERANCE_DEG      = 3.0;   // Accurate landing band (~1-2mm) without hunting
const int    DR4B_PREC_SETTLE_MS          = 40;    // Quick hold confirmation inside band
const int    DR4B_PREC_STALL_GRACE_MS     = 250;   // Spin-up grace before stall protection
const int    DR4B_PREC_STALL_TIME_MS      = 350;   // Stall confirmation window (ms)
const int    DR4B_PREC_TIMEOUT_MS         = 2500;  // Hard safety timeout

/* ========================================================================== */
/* ===================== AUTONOMOUS & IMU SETTINGS ========================== */
/* ========================================================================== */

// ---- Inertial Sensor (IMU) ----
const int    INERTIAL_SENSOR_PORT         = PORT5; // Mount flat & rigid on main chassis
const double IMU_ROTATION_SIGN            = 1.0;   // Flip to -1.0 ONLY if IMU is mounted upside-down
const int    IMU_CALIBRATE_TIMEOUT_MS     = 3500;  // Max wait during pre_auton calibration

// ---- Master Auton Speed Scale (0.50 = half speed, 0.625 = 1.25x faster, 1.00 = full match speed) ----
const double AUTON_SPEED_SCALE            = 0.625;

// ---- Drivetrain Distance & Turn Calibration ----
const double CM_PER_INCH                  = 2.54;
const double AUTON_DRIVE_DISTANCE_SCALE   = 1.00;  // Tune if actual cm != commanded cm (e.g. 50.0 / measured_cm)
const double AUTON_TRACK_WIDTH_IN         = 12.5;  // Fallback ONLY if IMU is unplugged (wheel-to-wheel width)
const double AUTON_ENCODER_TURN_SCALE     = 1.00;  // Fallback ONLY if IMU is unplugged

// ---- Straight Drive PID & Heading-Hold Tuning ----
const double AUTON_DRIVE_DEFAULT_SPEED    = 60.0 * AUTON_SPEED_SCALE; // Default straight drive speed (%)
const double AUTON_DRIVE_KP               = 0.45;  // Distance deceleration gain (% per motor deg remaining)
const double AUTON_DRIVE_KD               = 0.03;  // Damping gain to prevent distance overshoot
const double AUTON_DRIVE_MIN_SPEED_PCT    = 14.0;  // Minimum speed floor so wheels finish cleanly on tiles
const double AUTON_DRIVE_TOLERANCE_DEG    = 6.0;   // Finish tolerance (~0.5 cm on 4" wheels)
const int    AUTON_DRIVE_SETTLE_MS        = 50;    // Brief brake settle before next command
const int    AUTON_DRIVE_TIMEOUT_MS       = 6000;  // Safety timeout per drive move
const double AUTON_DRIVE_HEADING_KP       = 1.60;  // IMU heading-lock gain (% per deg drift)
const double AUTON_DRIVE_MAX_STEER_TRIM   = 18.0;  // Max steering correction (%)
const int    AUTON_DRIVE_STALL_GRACE_MS   = 300;   // Spin-up grace before obstacle stall check
const int    AUTON_DRIVE_STALL_WINDOW_MS  = 250;   // Stall confirmation window (ms)
const double AUTON_DRIVE_STALL_DEG        = 2.0;   // Min wheel deg moved per window

// ---- IMU Turn PID Tuning ----
const double AUTON_TURN_DEFAULT_SPEED     = 50.0 * AUTON_SPEED_SCALE; // Default turn speed (%)
const double AUTON_TURN_KP                = 0.65;  // Proportional turn gain (% per deg error)
const double AUTON_TURN_KI                = 0.15;  // Light integral trims final tile-scrub friction
const double AUTON_TURN_KD                = 0.055; // Derivative damping prevents turn overshoot
const double AUTON_TURN_INTEGRAL_ZONE     = 8.0;   // Only integrate inside ±8 deg of target
const double AUTON_TURN_INTEGRAL_MAX_PCT  = 10.0;  // Anti-windup cap (%)
const double AUTON_TURN_MIN_SPEED_PCT     = 14.0;  // Minimum turn floor to overcome tile friction
const double AUTON_TURN_ACCEL_PPS         = 350.0; // Smooth turn takeoff ramp (% per sec)
const double AUTON_TURN_TOLERANCE_DEG     = 1.5;   // Target heading band (±1.5 deg)
const int    AUTON_TURN_SETTLE_MS         = 60;    // Hold inside band before continuing
const int    AUTON_TURN_TIMEOUT_MS        = 3500;  // Safety timeout per turn

// ---- Auton DR4B Lift Speeds ----
const double AUTON_LIFT_UP_SPEED_PCT      = DR4B_PREC_MAX_UP_PCT * AUTON_SPEED_SCALE;
const double AUTON_LIFT_DOWN_SPEED_PCT    = DR4B_PREC_MAX_DOWN_PCT * AUTON_SPEED_SCALE;
const int    AUTON_LIFT_TIMEOUT_MS        = 4000;  // Safety timeout per auton lift move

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
    void setAtFirst(bool val) { atFirst = val; }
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

motor    ClawMotor      = motor(CLAW_MOTOR_PORT,     CLAW_MOTOR_REVERSED);
motor    RotationMotor  = motor(ROTATION_MOTOR_PORT, ROTATION_MOTOR_REVERSED);
inertial InertialSensor = inertial(INERTIAL_SENSOR_PORT);

bool   imuCalibrated          = false;
double autonTrackedHeadingDeg = 0.0;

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

volatile bool        autonActive            = false;
volatile bool        autonClawNeedsFullOpen = false;
volatile bool        macroIsRunning         = false;
volatile bool        driveIsMacroActive     = false;
volatile bool        clawClosingInProgress  = false;
volatile bool        xxUpgradeRequested     = false;
volatile MacroAction pendingMacroAction     = MacroAction::none;
double               lastClawXPressMs       = 0.0;
double               lastClawCloseStartMs   = 0.0;

// Universal abort check for ALL driver macros: L1 or R1 (or field disable) instantly aborts
bool isMacroAbortRequested() {
    if (autonActive) {
        return !canRunAutonomous();
    }
    return !canRunDriverControl() ||
           DR4B_UP_BUTTON.pressing() ||
           DR4B_DOWN_BUTTON.pressing();
}

// Mode-aware cancellation check for claw open/close/cinch loops (works in both Auton & Driver)
bool isClawMoveCancelled() {
    if (autonActive) {
        return !canRunAutonomous();
    }
    return !Competition.isEnabled() || (macroIsRunning && isMacroAbortRequested());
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
    Controller1.Screen.setCursor(row, 1);
    Controller1.Screen.print("%-19s", message);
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

    // Stage 1: Short efficient cinch pulse so cone seats tightly with minimal 5.5W heat
    const double cinchStartMs = Brain.Timer.time(msec);
    const double cinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_CINCH_VOLTS
                                                      : CLAW_CINCH_VOLTS;
    ClawMotor.setMaxTorque(CLAW_CINCH_TORQUE_PCT, percent);
    ClawMotor.spin(forward, cinchV, voltageUnits::volt);
    while (Brain.Timer.time(msec) - cinchStartMs < CLAW_CINCH_TIME_MS) {
        if (isClawMoveCancelled()) {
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

    // Brief gentle transition preload so gear backlash settles before latching cool V5 hold
    const double preloadV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                        : CLAW_HOLD_SQUEEZE_VOLTS;
    const int holdTorque = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_HOLD_TORQUE_PCT
                                                       : CLAW_PASSIVE_HOLD_TORQUE_PCT;
    ClawMotor.setMaxTorque(holdTorque, percent);
    ClawMotor.spin(forward, preloadV, voltageUnits::volt);
    const double settleStartMs = Brain.Timer.time(msec);
    while (Brain.Timer.time(msec) - settleStartMs < CLAW_SETTLE_TIME_MS) {
        if (isClawMoveCancelled()) {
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
// then engages firm cool-lock grip with 5.5W motor thermal protection.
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

    ClawMotor.setMaxTorque(CLAW_CLOSE_TORQUE_PCT, percent);
    ClawMotor.spin(forward, CLAW_CLOSE_SPEED_PERCENT, percent);

    while (true) {
        if (isClawMoveCancelled()) {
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

        if (nowMs - startTimeMs >= CLAW_CLOSE_TIMEOUT_MS) {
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
        if (!autonActive) {
            showControllerLine(2, "Claw: COOL HOLD");
        }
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

    // Layer 2: On-demand bump re-cinch (brief pulse if a bump pries jaws open > 2.5 deg)
    const int holdTorque = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_HOLD_TORQUE_PCT
                                                       : CLAW_PASSIVE_HOLD_TORQUE_PCT;
    if (clawRecinching) {
        if (curPos >= clawTightestPosDeg - 0.5 || (nowMs - clawRecinchStartMs) >= CLAW_RECINCH_MAX_MS) {
            clawRecinching       = false;
            clawLastRecinchEndMs = nowMs;
            clawTightestPosDeg   = curPos;
            clawInPassiveHold    = true;
            ClawMotor.setMaxTorque(holdTorque, percent);
            ClawMotor.stop(TARGET_STOP_MODE);
        } else {
            const double recinchV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_RECINCH_VOLTS
                                                                : CLAW_RECINCH_VOLTS;
            ClawMotor.setMaxTorque(CLAW_RECINCH_TORQUE_PCT, percent);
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
        ClawMotor.setMaxTorque(CLAW_RECINCH_TORQUE_PCT, percent);
        ClawMotor.spin(forward, recinchV, voltageUnits::volt);
        return;
    }

    // Layer 3: Lock into cool V5 position-hold right after brief 0.25s settle window
    if (!clawInPassiveHold && (nowMs - clawGripStartMs) >= CLAW_ACTIVE_HOLD_MAX_MS) {
        clawInPassiveHold = true;
        ClawMotor.setMaxTorque(holdTorque, percent);
        ClawMotor.stop(TARGET_STOP_MODE);
        return;
    }

    // Brief low-voltage transition preload before cool V5 hold engages
    if (!clawInPassiveHold) {
        const double holdV = (tempC >= CLAW_TEMP_WARM_C) ? CLAW_WARM_SQUEEZE_VOLTS
                                                         : CLAW_HOLD_SQUEEZE_VOLTS;
        ClawMotor.setMaxTorque(holdTorque, percent);
        ClawMotor.spin(forward, holdV, voltageUnits::volt);
    }
}

// Adaptive claw open: spins reverse until back at open zero point (or physical open stop),
// then re-zeros the open position so every subsequent grip starts from a clean 0.0 deg.
// Pass forceFullOpen = true after a preloaded start so the first open always finds the physical open stop.
MoveResult openClawAdaptive(bool forceFullOpen = false) {
    resetClawGripState();

    if (!ClawMotor.installed()) {
        ClawMotor.stop(FAULT_STOP_MODE);
        return MoveResult::deviceDisconnected;
    }

    const double startTimeMs  = Brain.Timer.time(msec);
    const double startPos     = ClawMotor.position(degrees);
    const bool   hadForwardTravel = !forceFullOpen && (startPos > 15.0);
    double lastPos            = startPos;
    double lastPosCheckMs     = startTimeMs + CLAW_SPINUP_GRACE_MS;

    ClawMotor.setMaxTorque(CLAW_OPEN_TORQUE_PCT, percent);
    ClawMotor.spin(reverse, CLAW_OPEN_SPEED_PERCENT, percent);

    while (true) {
        if (isClawMoveCancelled()) {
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
    const double maxTrim    = clampPercent(speedPercent * 0.30, 0.0, 15.0);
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
// Macro Engine (Universal L1/R1 Abort, Fast Concurrent DR4B & Drive)
// =====================================================================

// Step-driven DR4B position controller with upward gravity feedforward,
// breakaway speed floor (zero stuttering/struggling), filtered D-term,
// and takeoff-only accel ramp (no deceleration lag fighting the PID).
// Supports both one-way upward hops (Macro XX) and bidirectional precision (Macro A).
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
              bool   isAuton = false) {
        targetDeg         = clampPercent(target, 0.0, DR4B_MAX_LIMIT_DEG);
        maxUpPct          = maxUp;
        maxDownPct        = maxDown;
        toleranceDeg      = tolDeg;
        settleMs          = settle;
        timeoutMs         = timeout;
        stopAtOrAbove     = oneWayUp;
        autonMode         = isAuton;

        startTimeMs       = Brain.Timer.time(msec);
        prevPos           = getDr4bPositionDeg();
        filteredVelDegSec = 0.0;
        lastStallPos      = prevPos;
        lastStallCheckMs  = startTimeMs;
        integralTerm      = 0.0;
        cmdMagPct         = 0.0;
        prevErrorSign     = 0;
        settledMs         = 0;
        done              = false;
        result            = MoveResult::reachedTarget;

        Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
        Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    }

    bool step(double dtSec) {
        if (done) return true;

        const bool modeAllowed = autonMode ? canRunAutonomous() : canRunDriverControl();
        if (!modeAllowed) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            result = MoveResult::cancelled;
            done   = true;
            return true;
        }

        // Universal driver macro abort: L1 or R1 immediately hands control back smoothly
        if (!autonMode && (DR4B_UP_BUTTON.pressing() || DR4B_DOWN_BUTTON.pressing())) {
            result = MoveResult::cancelled;
            done   = true;
            return true;
        }

        if (!dr4bDevicesInstalled()) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(FAULT_STOP_MODE);
            result = MoveResult::deviceDisconnected;
            done   = true;
            return true;
        }

        const double nowMs      = Brain.Timer.time(msec);
        const double currentPos = getDr4bPositionDeg();
        const double error      = targetDeg - currentPos;
        const double absError   = (error < 0.0) ? -error : error;

        // Low-pass filtered velocity avoids V5 encoder step noise
        const double rawVel = (currentPos - prevPos) / dtSec;
        filteredVelDegSec   = 0.65 * filteredVelDegSec + 0.35 * rawVel;
        const double absVel = (filteredVelDegSec < 0.0) ? -filteredVelDegSec : filteredVelDegSec;

        // Fast one-way upward hop (Macro XX): latch hold the moment we reach/clear target
        if (stopAtOrAbove && currentPos >= targetDeg - toleranceDeg) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(DR4B_STOP_MODE);
            result = MoveResult::reachedTarget;
            done   = true;
            return true;
        }

        // Bidirectional precision target completion (Macro A)
        if (!stopAtOrAbove && absError <= toleranceDeg) {
            currentDr4bCmdPct = 0.0;
            cmdMagPct         = 0.0;
            if (!dr4bIsHolding) {
                stopDr4b(DR4B_STOP_MODE);
            }
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= settleMs) {
                result = MoveResult::reachedTarget;
                done   = true;
                return true;
            }
            prevPos = currentPos;
            return false;
        }
        settledMs = 0;

        // Stall guard (only after spin-up grace and when meaningfully away from target)
        if (nowMs - startTimeMs < DR4B_PREC_STALL_GRACE_MS) {
            lastStallPos     = currentPos;
            lastStallCheckMs = nowMs;
        } else if (nowMs - lastStallCheckMs >= DR4B_PREC_STALL_TIME_MS) {
            const double moved    = currentPos - lastStallPos;
            const double movedAbs = (moved < 0.0) ? -moved : moved;

            if (((absError > toleranceDeg * 2.0) || (targetDeg <= 0.1 && currentPos <= 20.0)) &&
                movedAbs < STALL_POSITION_THRESHOLD_DEG) {
                currentDr4bCmdPct = 0.0;
                stopDr4b(DR4B_STOP_MODE);
                if (targetDeg <= 0.1 && currentPos <= 20.0) {
                    result = MoveResult::reachedTarget;
                } else {
                    result = MoveResult::timedOut;
                }
                done = true;
                return true;
            }

            lastStallPos     = currentPos;
            lastStallCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            currentDr4bCmdPct = 0.0;
            stopDr4b(DR4B_STOP_MODE);
            result = MoveResult::timedOut;
            done   = true;
            return true;
        }

        const bool goingUp   = (error > 0.0);
        const int  errorSign = goingUp ? 1 : -1;
        if (prevErrorSign != 0 && errorSign != prevErrorSign) {
            integralTerm = 0.0;
            cmdMagPct    = 0.0;
        }
        prevErrorSign = errorSign;

        // Crisp PID + upward gravity feedforward (eliminates struggling under cone/arm load)
        const double ffTerm = goingUp ? DR4B_PREC_UP_FF_PCT : 0.0;
        const double pTerm  = error * DR4B_PREC_KP;
        if (absError <= DR4B_PREC_INTEGRAL_ZONE && absVel < 35.0) {
            integralTerm = clampPercent(integralTerm + error * DR4B_PREC_KI * dtSec,
                                        -DR4B_PREC_INTEGRAL_MAX_PCT,
                                        DR4B_PREC_INTEGRAL_MAX_PCT);
        } else if (absError > DR4B_PREC_INTEGRAL_ZONE) {
            integralTerm = 0.0;
        }
        const double dTerm = -filteredVelDegSec * DR4B_PREC_KD;

        double desiredSigned = pTerm + ffTerm + integralTerm + dTerm;

        // Strong minimum drive floor outside tolerance prevents low-RPM stutter/struggle
        if (goingUp) {
            if (desiredSigned < DR4B_PREC_MIN_UP_PCT) {
                desiredSigned = DR4B_PREC_MIN_UP_PCT;
            }
            if (desiredSigned > maxUpPct) {
                desiredSigned = maxUpPct;
            }
        } else {
            if (desiredSigned > -DR4B_PREC_MIN_DOWN_PCT) {
                desiredSigned = -DR4B_PREC_MIN_DOWN_PCT;
            }
            if (desiredSigned < -maxDownPct) {
                desiredSigned = -maxDownPct;
            }
        }

        // Smooth acceleration takeoff from breakaway floor; instant decel so PID lands cleanly
        const double desiredMag = (desiredSigned < 0.0) ? -desiredSigned : desiredSigned;
        const double accelStep  = DR4B_MACRO_ACCEL_PCT_PER_SEC * dtSec;
        if (desiredMag > cmdMagPct) {
            const double breakaway = goingUp ? DR4B_PREC_MIN_UP_PCT : DR4B_PREC_MIN_DOWN_PCT;
            if (cmdMagPct < breakaway) {
                cmdMagPct = breakaway;
            }
            cmdMagPct = slewToward(cmdMagPct, desiredMag, accelStep);
        } else {
            cmdMagPct = desiredMag;
        }

        currentDr4bCmdPct = goingUp ? cmdMagPct : -cmdMagPct;
        spinDr4bSynced(goingUp ? forward : reverse, cmdMagPct);

        prevPos = currentPos;
        return false;
    }
};

// Blocking precision DR4B move wrapper (used by Macro A and Autonomous)
MoveResult moveDr4bPrecision(double targetDegrees,
                             double maxUpPct,
                             double maxDownPct,
                             double toleranceDeg,
                             int    settleMs,
                             int    timeoutMs,
                             bool   isAuton = false) {
    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;
    Dr4bMoveController ctrl;
    ctrl.init(targetDegrees, maxUpPct, maxDownPct, toleranceDeg, settleMs, timeoutMs, false, isAuton);

    while (!ctrl.step(dtSec)) {
        if (isAuton) {
            maintainClawGrip();
        }
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return ctrl.result;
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

// Step-driven straight encoder drive controller (forward > 0, reverse < 0).
// Can run concurrently alongside Dr4bMoveController (Macro XX) or standalone (Macro A).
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
              int    holdMs) {
        dirSign           = (distanceInches >= 0.0) ? 1.0 : -1.0;
        const double absI = (distanceInches < 0.0) ? -distanceInches : distanceInches;
        targetDeg         = driveInchesToMotorDeg(absI);
        speedPct          = speed;
        accelPctPerSec    = accelPps;
        timeoutMs         = timeout;
        enableContactHold = contactHold;
        contactHoldMs     = holdMs;

        startLeftDeg      = getDriveSidePositionDeg(leftAxle2, leftAxle3);
        startRightDeg     = getDriveSidePositionDeg(rightAxle2, rightAxle3);
        startTimeMs       = Brain.Timer.time(msec);
        phaseStartMs      = startTimeMs;
        cmdMag            = 0.0;
        lastStallAvgDeg   = 0.0;
        lastStallCheckMs  = startTimeMs;
        phase             = Phase::driving;
        timedOut          = false;
        result            = MoveResult::reachedTarget;

        driveIsMacroActive   = true;
        currentLeftDrivePct  = 0.0;
        currentRightDrivePct = 0.0;
    }

    void cancel() {
        restoreDriveCoastMode();
        driveIsMacroActive = false;
        phase              = Phase::done;
        result             = MoveResult::cancelled;
    }

    bool step(double dtSec) {
        if (phase == Phase::done) return true;

        if (isMacroAbortRequested()) {
            cancel();
            return true;
        }

        const double nowMs = Brain.Timer.time(msec);

        if (phase == Phase::driving) {
            const double leftTraveled  = (getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg) * dirSign;
            const double rightTraveled = (getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg) * dirSign;
            const double avgTraveled   = (leftTraveled + rightTraveled) / 2.0;
            const double remainingDeg  = targetDeg - avgTraveled;

            if (remainingDeg <= 3.0) {
                stopAllDriveMotors(vex::brake);
                phaseStartMs = nowMs;
                phase        = Phase::braking;
                return false;
            }

            if (nowMs - startTimeMs >= timeoutMs) {
                timedOut = true;
                stopAllDriveMotors(vex::brake);
                phaseStartMs = nowMs;
                phase        = Phase::braking;
                return false;
            }

            // Stall detection: bar contact for push macros, obstacle guard for reverse backup
            const int    stallGraceMs  = enableContactHold ? MACRO_PUSH_STALL_GRACE_MS  : 250;
            const int    stallWindowMs = enableContactHold ? MACRO_PUSH_STALL_WINDOW_MS : 220;
            const double stallDeg      = enableContactHold ? MACRO_PUSH_STALL_DEG       : 2.0;

            if (nowMs - startTimeMs < stallGraceMs) {
                lastStallAvgDeg  = avgTraveled;
                lastStallCheckMs = nowMs;
            } else if (nowMs - lastStallCheckMs >= stallWindowMs) {
                const double moved    = avgTraveled - lastStallAvgDeg;
                const double movedAbs = (moved < 0.0) ? -moved : moved;
                if (movedAbs < stallDeg) {
                    if (enableContactHold && contactHoldMs > 0) {
                        const double pushOut = dirSign * speedPct;
                        driveSide(leftAxle2,  leftAxle3,  pushOut);
                        driveSide(rightAxle2, rightAxle3, pushOut);
                        phaseStartMs = nowMs;
                        phase        = Phase::contactHold;
                        return false;
                    }
                    timedOut = !enableContactHold;
                    stopAllDriveMotors(vex::brake);
                    phaseStartMs = nowMs;
                    phase        = Phase::braking;
                    return false;
                }
                lastStallAvgDeg  = avgTraveled;
                lastStallCheckMs = nowMs;
            }

            double desiredMag = speedPct;
            if (!enableContactHold && remainingDeg < 30.0) {
                desiredMag = clampPercent(remainingDeg * 1.2, 18.0, speedPct);
            }

            if (cmdMag < 14.0 && desiredMag > 14.0) {
                cmdMag = 14.0;
            }
            cmdMag = slewToward(cmdMag, desiredMag, accelPctPerSec * dtSec);

            const double headingErr = leftTraveled - rightTraveled;
            const double trim       = clampPercent(headingErr * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
            const double leftOut    = dirSign * clampPercent(cmdMag - trim, 0.0, 100.0);
            const double rightOut   = dirSign * clampPercent(cmdMag + trim, 0.0, 100.0);

            driveSide(leftAxle2,  leftAxle3,  leftOut);
            driveSide(rightAxle2, rightAxle3, rightOut);
            return false;
        }

        if (phase == Phase::contactHold) {
            if (nowMs - phaseStartMs >= contactHoldMs) {
                stopAllDriveMotors(vex::brake);
                phaseStartMs = nowMs;
                phase        = Phase::braking;
            }
            return false;
        }

        if (phase == Phase::braking) {
            if (nowMs - phaseStartMs >= 40.0) {
                restoreDriveCoastMode();
                driveIsMacroActive = false;
                phase              = Phase::done;
                result             = timedOut ? MoveResult::timedOut : MoveResult::reachedTarget;
                return true;
            }
            return false;
        }

        return true;
    }
};

// Blocking encoder drive wrapper (used by Macro A)
MoveResult driveMacroDistance(double distanceInches,
                              double speedPct,
                              double accelPctPerSec,
                              int    timeoutMs,
                              bool   enableContactHold,
                              int    contactHoldMs) {
    if (isMacroAbortRequested()) {
        return MoveResult::cancelled;
    }

    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;
    DriveMoveController ctrl;
    ctrl.init(distanceInches, speedPct, accelPctPerSec, timeoutMs, enableContactHold, contactHoldMs);

    while (!ctrl.step(dtSec)) {
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
    return ctrl.result;
}

void updateClawClosedDisplay() {
    if (clawInThermalCooldown) {
        showControllerLine(2, "Claw: COOL HOLD");
    } else {
        Controller1.Screen.setCursor(2, 1);
        Controller1.Screen.print("Claw: GRIP @ %3.0fd   ", getClawPositionDeg());
    }
}

// Step 2 of Macro 1 (XX): Instantly lift DR4B AND back up simultaneously!
void runXXPostCloseSequence() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    dr4bIsMoving = true;
    const double liftTargetDeg =
        clampPercent(getDr4bPositionDeg() + MACRO_XX_LIFT_DELTA_DEG, 0.0, DR4B_MAX_LIMIT_DEG);
    const double dtSec = CONTROL_LOOP_DELAY_MS / 1000.0;

    Dr4bMoveController liftCtrl;
    liftCtrl.init(liftTargetDeg,
                  MACRO_XX_LIFT_SPEED_PCT,
                  DR4B_PREC_MAX_DOWN_PCT,
                  MACRO_XX_LIFT_TOLERANCE_DEG,
                  0,
                  MACRO_XX_LIFT_TIMEOUT_MS,
                  true); // One-way upward hop: latch hold immediately once target is reached

    DriveMoveController driveCtrl;
    driveCtrl.init(-MACRO_XX_BACKUP_INCHES,
                   MACRO_XX_BACKUP_SPEED_PCT,
                   MACRO_XX_BACKUP_ACCEL_PPS,
                   MACRO_XX_BACKUP_TIMEOUT_MS,
                   false,
                   0);

    // Run both lift and straight reverse simultaneously in lockstep!
    while (!liftCtrl.done || driveCtrl.phase != DriveMoveController::Phase::done) {
        if (isMacroAbortRequested()) {
            driveCtrl.cancel();
            if (!canRunDriverControl()) {
                currentDr4bCmdPct = 0.0;
                stopDr4b(FAULT_STOP_MODE);
            }
            dr4bIsMoving = false;
            if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
            return;
        }

        if (!liftCtrl.done) {
            liftCtrl.step(dtSec);
            if (liftCtrl.done && liftCtrl.result == MoveResult::deviceDisconnected) {
                driveCtrl.cancel();
                break;
            }
        }

        if (driveCtrl.phase != DriveMoveController::Phase::done) {
            driveCtrl.step(dtSec);
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    if (!dr4bIsHolding && liftCtrl.result != MoveResult::deviceDisconnected) {
        currentDr4bCmdPct = 0.0;
        stopDr4b(DR4B_STOP_MODE);
    }
    dr4bIsMoving = false;

    if (liftCtrl.result == MoveResult::cancelled || driveCtrl.result == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (liftCtrl.result == MoveResult::deviceDisconnected) {
        showControllerLine(1, "DR4B: DEVICE ERR");
        Controller1.rumble("---");
    } else if (liftCtrl.result == MoveResult::reachedTarget &&
               driveCtrl.result == MoveResult::reachedTarget) {
        showControllerLine(1, "MACRO XX: DONE");
    } else if (canRunDriverControl()) {
        showControllerLine(1, "MACRO XX: TMOUT");
    }
}

// Handles normal single-click X claw toggle AND zero-delay double-click X macro upgrade
void runClawToggleOrXX() {
    if (!canRunDriverControl() || clawIsMoving) {
        clawClosingInProgress = false;
        xxUpgradeRequested    = false;
        macroIsRunning        = false;
        return;
    }

    clawIsMoving = true;
    const bool movingToClosed = clawState.isAtFirst();
    clawClosingInProgress     = movingToClosed;

    MoveResult result;
    if (movingToClosed) {
        result = closeClawOnAnyObject();
    } else {
        result = openClawAdaptive();
    }

    clawClosingInProgress = false;

    if (result == MoveResult::reachedTarget) {
        clawState.markMoveSucceeded();
    }

    // Release clawIsMoving BEFORE running lift/backup so maintainClawGrip() holds the cone!
    clawIsMoving = false;

    const bool runFollowUp = movingToClosed &&
                             (result == MoveResult::reachedTarget) &&
                             xxUpgradeRequested;
    xxUpgradeRequested = false;

    if (runFollowUp) {
        // Launch simultaneous lift + back-up IMMEDIATELY with zero screen-radio delay!
        macroIsRunning = true;
        runXXPostCloseSequence();
        updateClawClosedDisplay();
    } else if (result == MoveResult::reachedTarget) {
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

    macroIsRunning = false;
}

// Macro 2 (Button A): Ensure claw closed completely -> exact DR4B height -> forward bar push
void runBarPushMacro() {
    if (isMacroAbortRequested()) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    bool closedClawNow = false;

    // Step 1: Ensure the claw is closed completely before lifting
    if (clawState.isAtFirst()) {
        clawIsMoving = true;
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
        closedClawNow = true;
    }

    if (isMacroAbortRequested()) {
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 2: Lift/move DR4B crisply to exact target height (no screen-radio lag before starting)
    dr4bIsMoving = true;
    const MoveResult liftRes = moveDr4bPrecision(MACRO_PUSH_TARGET_HEIGHT_DEG,
                                                 DR4B_PREC_MAX_UP_PCT,
                                                 DR4B_PREC_MAX_DOWN_PCT,
                                                 DR4B_PREC_TOLERANCE_DEG,
                                                 DR4B_PREC_SETTLE_MS,
                                                 DR4B_PREC_TIMEOUT_MS);
    if (liftRes != MoveResult::reachedTarget) {
        dr4bIsMoving = false;
        if (closedClawNow) updateClawClosedDisplay();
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
        if (closedClawNow) updateClawClosedDisplay();
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
        return;
    }

    // Step 3: Immediately drive forward smoothly to push against the bar
    // (DR4B stays rigidly locked in hold at target height during push)
    const MoveResult pushRes = driveMacroDistance(MACRO_PUSH_DRIVE_INCHES,
                                                  MACRO_PUSH_DRIVE_SPEED_PCT,
                                                  MACRO_PUSH_ACCEL_PPS,
                                                  MACRO_PUSH_TIMEOUT_MS,
                                                  true,
                                                  MACRO_PUSH_CONTACT_HOLD_MS);
    dr4bIsMoving = false;

    if (closedClawNow) {
        updateClawClosedDisplay();
    }

    if (pushRes == MoveResult::cancelled) {
        if (canRunDriverControl()) showControllerLine(1, "MACRO: ABORTED");
    } else if (pushRes == MoveResult::reachedTarget) {
        Controller1.Screen.setCursor(1, 1);
        Controller1.Screen.print("A DONE @ %5.1fd    ", getDr4bPositionDeg());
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

    lastClawXPressMs = nowMs;
    if (clawState.isAtFirst()) {
        lastClawCloseStartMs  = nowMs;
        clawClosingInProgress = true; // Closes race window before worker task picks up action
    } else {
        lastClawCloseStartMs = 0.0;
    }
    pendingMacroAction = MacroAction::clawToggle;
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
/* ===================== AUTONOMOUS HELPER TOOLKIT ========================== */
/* ========================================================================== */

bool imuAvailable() {
    return InertialSensor.installed() && imuCalibrated && !InertialSensor.isCalibrating();
}

double getImuRotationDeg() {
    return InertialSensor.rotation(degrees) * IMU_ROTATION_SIGN;
}

double driveCmToMotorDeg(double cm) {
    return driveInchesToMotorDeg((cm / CM_PER_INCH) * AUTON_DRIVE_DISTANCE_SCALE);
}

// Wait while keeping claw cool-lock grip maintenance active and respecting 15s auton end
void autonWait(int ms) {
    const double startMs = Brain.Timer.time(msec);
    while (canRunAutonomous() && (Brain.Timer.time(msec) - startMs) < ms) {
        maintainClawGrip();
        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Initializes robot state at t = 0 of the 15-second autonomous period.
// startsPreloaded = true when a cone starts already inside/between the claw jaws.
void autonBegin(bool startsPreloaded = true, double startDr4bDeg = 0.0) {
    autonActive            = true;
    autonClawNeedsFullOpen = startsPreloaded;
    clawIsMoving           = false;
    rotationIsMoving       = false;
    dr4bIsMoving           = false;
    dr4bIsHolding          = false;
    currentLeftDrivePct    = 0.0;
    currentRightDrivePct   = 0.0;
    currentRotationCmdPct  = 0.0;
    currentDr4bCmdPct      = 0.0;
    resetClawGripState();
    resetMacroState();

    // Trust starting DR4B position so Driver Control will NOT re-home or wipe height after auton
    Dr4bLeftMotor.setPosition(startDr4bDeg, degrees);
    Dr4bRightMotor.setPosition(startDr4bDeg, degrees);
    dr4bHomed = true;
    stopDr4b(DR4B_STOP_MODE);

    // Use brake mode on drivetrain during autonomous for crisp stops
    leftAxle2.setStopping(vex::brake);
    leftAxle3.setStopping(vex::brake);
    rightAxle2.setStopping(vex::brake);
    rightAxle3.setStopping(vex::brake);
    stopAllDriveMotors(vex::brake);

    // Wait for Port 5 IMU calibration to finish if still calibrating so gyro bias never corrupts
    if (InertialSensor.installed()) {
        const double waitStartMs = Brain.Timer.time(msec);
        while (InertialSensor.isCalibrating() &&
               canRunAutonomous() &&
               (Brain.Timer.time(msec) - waitStartMs) < IMU_CALIBRATE_TIMEOUT_MS) {
            wait(20, msec);
        }
        wait(20, msec);
        InertialSensor.setRotation(0.0, degrees);
        InertialSensor.setHeading(0.0, degrees);
        imuCalibrated = !InertialSensor.isCalibrating();
    }
    autonTrackedHeadingDeg = 0.0;
}

// Close claw firmly onto a cone (reuses adaptive contact detection + cool-lock grip)
MoveResult autonClawClose() {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    clawIsMoving = true;
    const MoveResult res = closeClawOnAnyObject();
    if (res == MoveResult::reachedTarget) {
        clawState.setAtFirst(false); // Marked CLOSED / GRIPPED
    }
    clawIsMoving = false;
    return res;
}

// Open claw to drop cone (first open after a preloaded start finds & zeros the physical open stop)
MoveResult autonClawOpen() {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    clawIsMoving = true;
    const MoveResult res = openClawAdaptive(autonClawNeedsFullOpen);
    if (res == MoveResult::reachedTarget) {
        autonClawNeedsFullOpen = false;
        clawState.setAtFirst(true); // Marked OPEN
    }
    clawIsMoving = false;
    return res;
}

// Move DR4B to an exact motor-degree height (0 = bottom, 650 = max)
MoveResult autonLiftTo(double targetDeg,
                       double maxUpPct   = AUTON_LIFT_UP_SPEED_PCT,
                       double maxDownPct = AUTON_LIFT_DOWN_SPEED_PCT,
                       int    timeoutMs  = AUTON_LIFT_TIMEOUT_MS) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double clampedTarget = clampPercent(targetDeg, 0.0, DR4B_MAX_LIMIT_DEG);
    const double curPos        = getDr4bPositionDeg();
    if ((clampedTarget - curPos < 0.0 ? curPos - clampedTarget : clampedTarget - curPos) <= DR4B_PREC_TOLERANCE_DEG) {
        stopDr4b(DR4B_STOP_MODE);
        return MoveResult::reachedTarget;
    }

    const double safeUpPct   = (maxUpPct   < DR4B_PREC_MIN_UP_PCT)   ? DR4B_PREC_MIN_UP_PCT   : maxUpPct;
    const double safeDownPct = (maxDownPct < DR4B_PREC_MIN_DOWN_PCT) ? DR4B_PREC_MIN_DOWN_PCT : maxDownPct;

    dr4bIsMoving = true;
    const MoveResult res = moveDr4bPrecision(clampedTarget,
                                             safeUpPct,
                                             safeDownPct,
                                             DR4B_PREC_TOLERANCE_DEG,
                                             DR4B_PREC_SETTLE_MS,
                                             timeoutMs,
                                             true);
    dr4bIsMoving = false;
    return res;
}

// Move DR4B up (+deltaDeg) or down (-deltaDeg) relative to current height
MoveResult autonLiftBy(double deltaDeg,
                       double maxUpPct   = AUTON_LIFT_UP_SPEED_PCT,
                       double maxDownPct = AUTON_LIFT_DOWN_SPEED_PCT,
                       int    timeoutMs  = AUTON_LIFT_TIMEOUT_MS) {
    return autonLiftTo(getDr4bPositionDeg() + deltaDeg, maxUpPct, maxDownPct, timeoutMs);
}

// Rotate wrist to target degrees (0 = home, 180 = flipped)
MoveResult autonWristTo(double targetDeg) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    rotationIsMoving = true;
    const double scaledMax = clampPercent(ROTATION_MAX_SPEED_PERCENT * AUTON_SPEED_SCALE,
                                          ROTATION_MIN_SPEED_PERCENT,
                                          ROTATION_MAX_SPEED_PERCENT);
    const MoveResult res = moveUsingMotorEncoder(RotationMotor,
                                                 targetDeg,
                                                 ROTATION_KP,
                                                 ROTATION_MIN_SPEED_PERCENT,
                                                 scaledMax,
                                                 brake,
                                                 false);
    if (res == MoveResult::reachedTarget) {
        const double distHome = (targetDeg - ROTATION_HOME_TARGET_DEG < 0.0)
                                    ? -(targetDeg - ROTATION_HOME_TARGET_DEG)
                                    :  (targetDeg - ROTATION_HOME_TARGET_DEG);
        const double distTurn = (targetDeg - ROTATION_TURNED_TARGET_DEG < 0.0)
                                    ? -(targetDeg - ROTATION_TURNED_TARGET_DEG)
                                    :  (targetDeg - ROTATION_TURNED_TARGET_DEG);
        rotationState.setAtFirst(distHome <= distTurn);
    }
    rotationIsMoving = false;
    return res;
}

// Straight precision drive in CENTIMETERS (+ = forward, - = backward).
// Automatically holds IMU heading (with encoder-sync fallback) and applies anti-tip scaling
// whenever the DR4B is raised.
MoveResult autonDriveCm(double distanceCm,
                        double maxSpeedPct = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs   = AUTON_DRIVE_TIMEOUT_MS) {
    if (!canRunAutonomous()) return MoveResult::cancelled;
    const double absCm = (distanceCm < 0.0) ? -distanceCm : distanceCm;
    if (absCm < 0.2) {
        stopAllDriveMotors(vex::brake);
        return MoveResult::reachedTarget;
    }

    const double targetSignedDeg = driveCmToMotorDeg(distanceCm);
    const double startLeftDeg    = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double startRightDeg   = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    const double holdHeadingDeg  = autonTrackedHeadingDeg;
    const double dtSec           = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs     = Brain.Timer.time(msec);

    double prevAvgSigned     = 0.0;
    double filteredVelDegSec = 0.0;
    double cmdMag            = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;
    double lastStallPos      = 0.0;
    double lastStallCheckMs  = startTimeMs;

    while (true) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::cancelled;
        }

        maintainClawGrip();

        const double nowMs         = Brain.Timer.time(msec);
        const double leftSigned    = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg;
        const double rightSigned   = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned     = (leftSigned + rightSigned) / 2.0;
        const double errorDeg      = targetSignedDeg - avgSigned;
        const double absErrorDeg   = (errorDeg < 0.0) ? -errorDeg : errorDeg;

        const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
        filteredVelDegSec   = 0.65 * filteredVelDegSec + 0.35 * rawVel;
        prevAvgSigned       = avgSigned;

        // Arrived inside tolerance band -> brake and confirm settle
        if (absErrorDeg <= AUTON_DRIVE_TOLERANCE_DEG) {
            stopAllDriveMotors(vex::brake);
            cmdMag = 0.0;
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= AUTON_DRIVE_SETTLE_MS) {
                return MoveResult::reachedTarget;
            }
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }
        settledMs = 0;

        // Obstacle / wall stall protection so a bump never burns the whole 15s clock
        if (nowMs - startTimeMs < AUTON_DRIVE_STALL_GRACE_MS) {
            lastStallPos     = avgSigned;
            lastStallCheckMs = nowMs;
        } else if (nowMs - lastStallCheckMs >= AUTON_DRIVE_STALL_WINDOW_MS) {
            const double moved    = avgSigned - lastStallPos;
            const double movedAbs = (moved < 0.0) ? -moved : moved;
            if (movedAbs < AUTON_DRIVE_STALL_DEG) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::timedOut;
            }
            lastStallPos     = avgSigned;
            lastStallCheckMs = nowMs;
        }

        if (nowMs - startTimeMs >= timeoutMs) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::timedOut;
        }

        // Height-aware anti-tip cap + smooth takeoff slew
        const double liftDeg       = getDr4bPositionDeg();
        const double antiTipCap    = maxSpeedPct * getAntiTipDriveMultiplier(liftDeg);
        const double effectiveMax  = (antiTipCap < AUTON_DRIVE_MIN_SPEED_PCT)
                                         ? AUTON_DRIVE_MIN_SPEED_PCT
                                         : antiTipCap;
        const double slewRatePps   = getAntiTipDriveSlewRate(liftDeg);

        const double errSignDbl      = (errorDeg >= 0.0) ? 1.0 : -1.0;
        const int    errSign         = (errorDeg >= 0.0) ? 1 : -1;
        if (prevErrSign != 0 && errSign != prevErrSign) {
            cmdMag = 0.0;
        }
        prevErrSign = errSign;

        // Direction ALWAYS follows errorDeg; D-term only brakes smoothly and NEVER flips direction
        const double velTowardTarget = filteredVelDegSec * errSignDbl;
        const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_DRIVE_KD) : 0.0;
        double       desiredMag      = absErrorDeg * AUTON_DRIVE_KP - brakeD;
        desiredMag = clampPercent(desiredMag, AUTON_DRIVE_MIN_SPEED_PCT, effectiveMax);

        if (desiredMag > cmdMag) {
            if (cmdMag < AUTON_DRIVE_MIN_SPEED_PCT) {
                cmdMag = AUTON_DRIVE_MIN_SPEED_PCT;
            }
            cmdMag = slewToward(cmdMag, desiredMag, slewRatePps * dtSec);
        } else {
            cmdMag = desiredMag; // Immediate PD deceleration so robot stops right on target
        }

        const double baseOut = errSignDbl * cmdMag;

        // Heading-hold steering trim (IMU primary, wheel encoder sync fallback)
        double steerTrim = 0.0;
        if (imuAvailable()) {
            const double headingErr = holdHeadingDeg - getImuRotationDeg();
            steerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                     -AUTON_DRIVE_MAX_STEER_TRIM,
                                      AUTON_DRIVE_MAX_STEER_TRIM);
        } else {
            const double encDiff = leftSigned - rightSigned;
            steerTrim = clampPercent(-encDiff * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
        }

        const double leftOut  = clampPercent(baseOut + steerTrim, -100.0, 100.0);
        const double rightOut = clampPercent(baseOut - steerTrim, -100.0, 100.0);

        driveSide(leftAxle2,  leftAxle3,  leftOut);
        driveSide(rightAxle2, rightAxle3, rightOut);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Convenience wrapper if you ever want to plug in INCHES instead of centimeters
MoveResult autonDriveIn(double distanceInches,
                        double maxSpeedPct = AUTON_DRIVE_DEFAULT_SPEED,
                        int    timeoutMs   = AUTON_DRIVE_TIMEOUT_MS) {
    return autonDriveCm(distanceInches * CM_PER_INCH, maxSpeedPct, timeoutMs);
}

// Turn to an EXACT field heading in degrees (0 = start facing, +90 = right, -90 = left)
MoveResult autonTurnTo(double targetHeadingDeg,
                       double maxSpeedPct = AUTON_TURN_DEFAULT_SPEED,
                       int    timeoutMs   = AUTON_TURN_TIMEOUT_MS) {
    if (!canRunAutonomous()) return MoveResult::cancelled;

    const double deltaFallbackDeg = targetHeadingDeg - autonTrackedHeadingDeg;
    autonTrackedHeadingDeg = targetHeadingDeg;

    const double dtSec       = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs = Brain.Timer.time(msec);

    // Fallback encoder turn if Port 5 IMU is not connected/calibrated
    if (!imuAvailable()) {
        const double absDeg = (deltaFallbackDeg < 0.0) ? -deltaFallbackDeg : deltaFallbackDeg;
        if (absDeg < 0.5) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::reachedTarget;
        }
        const double turnSign     = (deltaFallbackDeg >= 0.0) ? 1.0 : -1.0;
        const double arcIn        = (absDeg / 360.0) * 3.14159265 * AUTON_TRACK_WIDTH_IN * AUTON_ENCODER_TURN_SCALE;
        const double targetEncDeg = driveInchesToMotorDeg(arcIn);
        const double startL       = getDriveSidePositionDeg(leftAxle2, leftAxle3);
        const double startR       = getDriveSidePositionDeg(rightAxle2, rightAxle3);
        double       cmdMag       = 0.0;

        while (true) {
            if (!canRunAutonomous()) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::cancelled;
            }
            maintainClawGrip();

            const double nowMs     = Brain.Timer.time(msec);
            const double dL        = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startL;
            const double dR        = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startR;
            const double turnedDeg = ((dL - dR) / 2.0) * turnSign;
            const double remDeg    = targetEncDeg - turnedDeg;

            if (remDeg <= 4.0) {
                stopAllDriveMotors(vex::brake);
                autonWait(AUTON_TURN_SETTLE_MS);
                return MoveResult::reachedTarget;
            }
            if (nowMs - startTimeMs >= timeoutMs) {
                stopAllDriveMotors(vex::brake);
                return MoveResult::timedOut;
            }

            const double liftCap   = maxSpeedPct * getAntiTipDriveMultiplier(getDr4bPositionDeg());
            const double effMax    = (liftCap < AUTON_TURN_MIN_SPEED_PCT) ? AUTON_TURN_MIN_SPEED_PCT : liftCap;
            const double desMag    = clampPercent(remDeg * 0.45, AUTON_TURN_MIN_SPEED_PCT, effMax);
            cmdMag = (desMag > cmdMag) ? slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec) : desMag;

            driveSide(leftAxle2,  leftAxle3,   turnSign * cmdMag);
            driveSide(rightAxle2, rightAxle3, -turnSign * cmdMag);
            wait(CONTROL_LOOP_DELAY_MS, msec);
        }
    }

    // Primary: Closed-loop IMU PID turn (Port 5)
    double prevError         = targetHeadingDeg - getImuRotationDeg();
    double filteredDeriv     = 0.0;
    double integralTerm      = 0.0;
    double cmdMag            = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;

    while (true) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::cancelled;
        }

        maintainClawGrip();

        const double nowMs    = Brain.Timer.time(msec);
        const double curRot   = getImuRotationDeg();
        const double error    = targetHeadingDeg - curRot;
        const double absError = (error < 0.0) ? -error : error;

        const double rawDeriv = (error - prevError) / dtSec;
        filteredDeriv         = 0.65 * filteredDeriv + 0.35 * rawDeriv;
        prevError             = error;

        if (absError <= AUTON_TURN_TOLERANCE_DEG) {
            stopAllDriveMotors(vex::brake);
            cmdMag = 0.0;
            settledMs += CONTROL_LOOP_DELAY_MS;
            if (settledMs >= AUTON_TURN_SETTLE_MS) {
                return MoveResult::reachedTarget;
            }
            wait(CONTROL_LOOP_DELAY_MS, msec);
            continue;
        }
        settledMs = 0;

        if (nowMs - startTimeMs >= timeoutMs) {
            stopAllDriveMotors(vex::brake);
            return MoveResult::timedOut;
        }

        const double errSignDbl = (error >= 0.0) ? 1.0 : -1.0;
        const int    errSign    = (error >= 0.0) ? 1 : -1;
        if (prevErrSign != 0 && errSign != prevErrSign) {
            integralTerm = 0.0;
            cmdMag       = 0.0;
        }
        prevErrSign = errSign;

        if (absError <= AUTON_TURN_INTEGRAL_ZONE) {
            integralTerm = clampPercent(integralTerm + error * AUTON_TURN_KI * dtSec,
                                        -AUTON_TURN_INTEGRAL_MAX_PCT,
                                         AUTON_TURN_INTEGRAL_MAX_PCT);
        } else {
            integralTerm = 0.0;
        }

        const double liftCap = maxSpeedPct * getAntiTipDriveMultiplier(getDr4bPositionDeg());
        const double effMax  = (liftCap < AUTON_TURN_MIN_SPEED_PCT) ? AUTON_TURN_MIN_SPEED_PCT : liftCap;

        // Direction ALWAYS follows error; D-term brakes smoothly and NEVER flips direction into oscillation
        const double velTowardTarget = -filteredDeriv * errSignDbl;
        const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_TURN_KD) : 0.0;
        const double iAlongErr       = integralTerm * errSignDbl;
        double       desMag          = absError * AUTON_TURN_KP + iAlongErr - brakeD;
        desMag = clampPercent(desMag, AUTON_TURN_MIN_SPEED_PCT, effMax);

        if (desMag > cmdMag) {
            if (cmdMag < AUTON_TURN_MIN_SPEED_PCT) {
                cmdMag = AUTON_TURN_MIN_SPEED_PCT;
            }
            cmdMag = slewToward(cmdMag, desMag, AUTON_TURN_ACCEL_PPS * dtSec);
        } else {
            cmdMag = desMag;
        }

        const double signedTurn = errSignDbl * cmdMag;
        driveSide(leftAxle2,  leftAxle3,   signedTurn);
        driveSide(rightAxle2, rightAxle3, -signedTurn);

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }
}

// Relative turn in degrees (+ = RIGHT / clockwise, - = LEFT / counter-clockwise).
// Accumulates onto autonTrackedHeadingDeg so small errors never stack across turns!
MoveResult autonTurn(double deltaDeg,
                     double maxSpeedPct = AUTON_TURN_DEFAULT_SPEED,
                     int    timeoutMs   = AUTON_TURN_TIMEOUT_MS) {
    return autonTurnTo(autonTrackedHeadingDeg + deltaDeg, maxSpeedPct, timeoutMs);
}

// Simultaneous drive (cm) + DR4B lift (motor deg) helper to save time in 15s autonomous!
// Set liftStartAfterCm > 0 to drive that many cm first before the DR4B begins rising mid-drive.
void autonDriveAndLiftCm(double distanceCm,
                         double liftTargetDeg,
                         double liftStartAfterCm = 0.0,
                         double driveSpeedPct    = AUTON_DRIVE_DEFAULT_SPEED,
                         int    timeoutMs        = AUTON_DRIVE_TIMEOUT_MS) {
    if (!canRunAutonomous()) return;

    const double targetSignedDeg = driveCmToMotorDeg(distanceCm);
    const double liftTriggerDeg  = driveCmToMotorDeg(liftStartAfterCm < 0.0 ? 0.0 : liftStartAfterCm);
    const double startLeftDeg    = getDriveSidePositionDeg(leftAxle2, leftAxle3);
    const double startRightDeg   = getDriveSidePositionDeg(rightAxle2, rightAxle3);
    const double holdHeadingDeg  = autonTrackedHeadingDeg;
    const double dtSec           = CONTROL_LOOP_DELAY_MS / 1000.0;
    const double startTimeMs     = Brain.Timer.time(msec);

    const double safeUpPct   = (AUTON_LIFT_UP_SPEED_PCT   < DR4B_PREC_MIN_UP_PCT)   ? DR4B_PREC_MIN_UP_PCT   : AUTON_LIFT_UP_SPEED_PCT;
    const double safeDownPct = (AUTON_LIFT_DOWN_SPEED_PCT < DR4B_PREC_MIN_DOWN_PCT) ? DR4B_PREC_MIN_DOWN_PCT : AUTON_LIFT_DOWN_SPEED_PCT;

    dr4bIsMoving = true;
    Dr4bMoveController liftCtrl;
    bool   liftStarted       = false;
    bool   driveDone         = ((distanceCm < 0.0 ? -distanceCm : distanceCm) < 0.2);
    double prevAvgSigned     = 0.0;
    double filteredVelDegSec = 0.0;
    double cmdMag            = 0.0;
    int    prevErrSign       = 0;
    int    settledMs         = 0;
    double lastStallPos      = 0.0;
    double lastStallCheckMs  = startTimeMs;

    while (!driveDone || !liftStarted || !liftCtrl.done) {
        if (!canRunAutonomous()) {
            stopAllDriveMotors(vex::brake);
            stopDr4b(FAULT_STOP_MODE);
            dr4bIsMoving = false;
            return;
        }

        maintainClawGrip();

        const double leftSigned  = getDriveSidePositionDeg(leftAxle2, leftAxle3) - startLeftDeg;
        const double rightSigned = getDriveSidePositionDeg(rightAxle2, rightAxle3) - startRightDeg;
        const double avgSigned   = (leftSigned + rightSigned) / 2.0;
        const double avgAbsDeg   = (avgSigned < 0.0) ? -avgSigned : avgSigned;

        if (!liftStarted && (avgAbsDeg >= liftTriggerDeg || driveDone)) {
            liftCtrl.init(liftTargetDeg,
                          safeUpPct,
                          safeDownPct,
                          DR4B_PREC_TOLERANCE_DEG,
                          DR4B_PREC_SETTLE_MS,
                          AUTON_LIFT_TIMEOUT_MS,
                          false,
                          true);
            liftStarted = true;
        }

        if (liftStarted && !liftCtrl.done) {
            liftCtrl.step(dtSec);
        }

        if (!driveDone) {
            const double nowMs       = Brain.Timer.time(msec);
            const double errorDeg    = targetSignedDeg - avgSigned;
            const double absErrorDeg = (errorDeg < 0.0) ? -errorDeg : errorDeg;

            const double rawVel = (avgSigned - prevAvgSigned) / dtSec;
            filteredVelDegSec   = 0.65 * filteredVelDegSec + 0.35 * rawVel;
            prevAvgSigned       = avgSigned;

            if (absErrorDeg <= AUTON_DRIVE_TOLERANCE_DEG) {
                stopAllDriveMotors(vex::brake);
                cmdMag = 0.0;
                settledMs += CONTROL_LOOP_DELAY_MS;
                if (settledMs >= AUTON_DRIVE_SETTLE_MS) {
                    driveDone = true;
                }
            } else if (nowMs - startTimeMs >= timeoutMs) {
                stopAllDriveMotors(vex::brake);
                driveDone = true;
            } else {
                settledMs = 0;

                // Obstacle / wall stall protection
                if (nowMs - startTimeMs < AUTON_DRIVE_STALL_GRACE_MS) {
                    lastStallPos     = avgSigned;
                    lastStallCheckMs = nowMs;
                } else if (nowMs - lastStallCheckMs >= AUTON_DRIVE_STALL_WINDOW_MS) {
                    const double moved    = avgSigned - lastStallPos;
                    const double movedAbs = (moved < 0.0) ? -moved : moved;
                    if (movedAbs < AUTON_DRIVE_STALL_DEG) {
                        stopAllDriveMotors(vex::brake);
                        driveDone = true;
                        wait(CONTROL_LOOP_DELAY_MS, msec);
                        continue;
                    }
                    lastStallPos     = avgSigned;
                    lastStallCheckMs = nowMs;
                }

                const double liftDeg      = getDr4bPositionDeg();
                const double antiTipCap   = driveSpeedPct * getAntiTipDriveMultiplier(liftDeg);
                const double effectiveMax = (antiTipCap < AUTON_DRIVE_MIN_SPEED_PCT)
                                                ? AUTON_DRIVE_MIN_SPEED_PCT
                                                : antiTipCap;
                const double slewRatePps  = getAntiTipDriveSlewRate(liftDeg);

                const double errSignDbl   = (errorDeg >= 0.0) ? 1.0 : -1.0;
                const int    errSign      = (errorDeg >= 0.0) ? 1 : -1;
                if (prevErrSign != 0 && errSign != prevErrSign) {
                    cmdMag = 0.0;
                }
                prevErrSign = errSign;

                // Direction ALWAYS follows errorDeg; D-term only brakes and NEVER flips direction
                const double velTowardTarget = filteredVelDegSec * errSignDbl;
                const double brakeD          = (velTowardTarget > 0.0) ? (velTowardTarget * AUTON_DRIVE_KD) : 0.0;
                double       desiredMag      = absErrorDeg * AUTON_DRIVE_KP - brakeD;
                desiredMag = clampPercent(desiredMag, AUTON_DRIVE_MIN_SPEED_PCT, effectiveMax);

                if (desiredMag > cmdMag) {
                    if (cmdMag < AUTON_DRIVE_MIN_SPEED_PCT) cmdMag = AUTON_DRIVE_MIN_SPEED_PCT;
                    cmdMag = slewToward(cmdMag, desiredMag, slewRatePps * dtSec);
                } else {
                    cmdMag = desiredMag;
                }

                const double baseOut = errSignDbl * cmdMag;
                double steerTrim = 0.0;
                if (imuAvailable()) {
                    const double headingErr = holdHeadingDeg - getImuRotationDeg();
                    steerTrim = clampPercent(headingErr * AUTON_DRIVE_HEADING_KP,
                                             -AUTON_DRIVE_MAX_STEER_TRIM,
                                              AUTON_DRIVE_MAX_STEER_TRIM);
                } else {
                    steerTrim = clampPercent(-(leftSigned - rightSigned) * MACRO_DRIVE_STRAIGHT_KP, -12.0, 12.0);
                }

                driveSide(leftAxle2,  leftAxle3,  clampPercent(baseOut + steerTrim, -100.0, 100.0));
                driveSide(rightAxle2, rightAxle3, clampPercent(baseOut - steerTrim, -100.0, 100.0));
            }
        }

        wait(CONTROL_LOOP_DELAY_MS, msec);
    }

    stopAllDriveMotors(vex::brake);
    dr4bIsMoving = false;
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
/*  devices, zero sensors/encoders, calibrate IMU, and draw Brain screen.    */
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
        if (!DR4B_AUTO_HOME_AT_STARTUP) {
            dr4bHomed = true;
        }

        drawBrainArtBackdrop();

        // 4. Calibrate Port 5 Inertial Sensor while robot is stationary
        imuCalibrated = false;
        if (InertialSensor.installed()) {
            Brain.Screen.setPenWidth(2);
            Brain.Screen.setPenColor("#FFFFFF");
            Brain.Screen.setFillColor("#D97706");
            Brain.Screen.drawRectangle(4, 4, 472, 42);
            Brain.Screen.setFont(fontType::mono30);
            Brain.Screen.setPenColor("#FFFFFF");
            Brain.Screen.printAt(22, 34, false, "IMU CALIBRATING... WAIT");
            Brain.Screen.setFont(fontType::mono20);

            InertialSensor.calibrate();
            const double calStartMs = Brain.Timer.time(msec);
            while (InertialSensor.isCalibrating() &&
                   (Brain.Timer.time(msec) - calStartMs) < IMU_CALIBRATE_TIMEOUT_MS) {
                wait(20, msec);
            }
            InertialSensor.setRotation(0.0, degrees);
            InertialSensor.setHeading(0.0, degrees);
            imuCalibrated = !InertialSensor.isCalibrating();
            drawNormalBrainHeader();
        }

        showBrainTelemetry();
    }
}

/* ========================================================================== */
/* ======= 15-SECOND AUTONOMOUS VALUES (PLUG IN YOUR NUMBERS HERE!) ========= */
/* ========================================================================== */
// Distances   : CENTIMETERS (cm). All constants below are positive magnitudes.
// Turns       : DEGREES. Positive (+) = turn RIGHT, Negative (-) = turn LEFT.
// Lift Heights: DR4B MOTOR DEGREES (0 = bottom, 650 = max; read "DR4B" on Brain).

// ---- Cone #1 (Preloaded in claw, DR4B starts lowered at 0 deg) ----
const double AUTON_S1_FWD_CM          = 38.0;   // Step 1:  Move forward (cm)
const double AUTON_S1_LIFT_AFTER_CM   = 10.0;   // Step 1b: Start lifting after driving this many cm
const double AUTON_S2_LIFT_DEG        = 200.0;  // Step 2:  Lift DR4B up (deg)
const double AUTON_S3_TURN_DEG        = -90.0;  // Step 3:  Turn 90 deg left (mirrored)
const double AUTON_S4_FWD_CM          = 39.0;   // Step 4:  Move forward to drop spot (cm)
const double AUTON_S5_LOWER_DEG       = 0.0;    // Step 5:  Lower DR4B all the way down before dropping (deg)
// Step 6: Drop cone #1 (opens claw fully & calibrates open zero)

// ---- Cone #2 (Back out, pick up second cone, turn right, score, back away) ----
const double AUTON_S7_BACK_CM         = 38.0;   // Step 7a: Move backwards away from goal (cm)
const double AUTON_S7_PICKUP_LIFT_DEG = 0.0;    // Step 7b: Lower DR4B to floor pickup height (deg)
const double AUTON_S8_TURN_DEG        = 90.0;   // Step 8:  Turn 90 deg right (mirrored)
const double AUTON_S9_FWD_CM          = 40.0;   // Step 9:  Move forward to second cone (cm)
// Step 10: Pick up cone #2 (closes claw)
const double AUTON_S11_LIFT_DEG       = 280.0;  // Step 11a: Lift DR4B with cone #2 (deg)
const double AUTON_S11_TURN_DEG       = 125.0;  // Step 11b: Turn right toward goal (deg, positive = right, mirrored)
const double AUTON_S12_FWD_CM         = 52.0;   // Step 12a: Move forward to drop spot (cm)
const double AUTON_S12_DROP_DEG       = 200.0;  // Step 12b: Lower DR4B to drop height (deg; match S11 if no lower)
// Step 13: Let go (open claw) & back up a bit
const double AUTON_S13_BACK_CM        = 30.0;   // Step 13:  Back up after release (cm)

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*                                                                           */
/*  Runs during the 15-second Autonomous period when enabled by Field        */
/*  Control. Driver controller inputs are disabled during this period.       */
/*---------------------------------------------------------------------------*/
void autonomous(void) {
    // Start with DR4B lowered (0 deg) and preloaded cone in claw
    autonBegin(true, 0.0);

    // Grab/cinch preloaded cone firmly right at t = 0
    autonClawClose();

    // --- Cone #1 ---
    // Step 1 & 2: Drive forward X cm, starting to lift after AUTON_S1_LIFT_AFTER_CM
    autonDriveAndLiftCm(AUTON_S1_FWD_CM, AUTON_S2_LIFT_DEG, AUTON_S1_LIFT_AFTER_CM);
    autonTurn(AUTON_S3_TURN_DEG);               // Step 3: Turn 90 deg left (mirrored)
    autonDriveCm(AUTON_S4_FWD_CM);              // Step 4: Move forward X cm
    autonLiftTo(AUTON_S5_LOWER_DEG);            // Step 5: Lower DR4B all the way down
    autonClawOpen();                            // Step 6: Drop cone #1

    // --- Cone #2 ---
    autonDriveCm(-AUTON_S7_BACK_CM);            // Step 7a: Move backwards X cm
    autonLiftTo(AUTON_S7_PICKUP_LIFT_DEG);      // Step 7b: Lower DR4B to pickup height
    autonTurn(AUTON_S8_TURN_DEG);               // Step 8:  Turn 90 deg right (mirrored)
    autonDriveCm(AUTON_S9_FWD_CM);              // Step 9:  Move forward X cm
    autonClawClose();                           // Step 10: Pick up cone #2
    autonLiftTo(AUTON_S11_LIFT_DEG);            // Step 11a: Lift cone #2
    autonTurn(AUTON_S11_TURN_DEG);              // Step 11b: Turn right X deg (mirrored)
    autonDriveCm(AUTON_S12_FWD_CM);             // Step 12a: Move forward X cm
    autonLiftTo(AUTON_S12_DROP_DEG);            // Step 12b: Lower to drop height
    autonClawOpen();                            // Step 13a: Let go
    autonDriveCm(-AUTON_S13_BACK_CM);           // Step 13b: Back up a bit, done!

    stopAllDriveMotors(vex::brake);
    autonActive = false;
}

/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*                                                                           */
/*  Runs during the 1:45 Driver Controlled period (and standalone practice). */
/*---------------------------------------------------------------------------*/
void usercontrol(void) {
    // Clear any movement locks and ramp states left over if previously disabled mid-move
    autonActive           = false;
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
    // Run pre-autonomous setup FIRST so Port 5 IMU finishes calibrating before auton can start
    pre_auton();

    // Set up callbacks for autonomous and driver control periods
    Competition.autonomous(autonomous);
    Competition.drivercontrol(usercontrol);

    // Bind driver control button callbacks once (all guarded by canRunDriverControl())
    CLAW_TOGGLE_BUTTON.pressed(onClawXPressed);
    MACRO_PUSH_BUTTON.pressed(onPushMacroAPressed);
    ROTATION_TOGGLE_BUTTON.pressed(toggleRotation);
    ROTATION_HOME_BUTTON.pressed(rotateToHome);
    SPEED_UP_BUTTON.pressed(increaseSpeed);
    SPEED_DOWN_BUTTON.pressed(decreaseSpeed);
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