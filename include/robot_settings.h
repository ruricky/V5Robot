#pragma once

#include "vex.h"

/* ========================================================================== */
/* ===================== DRIVETRAIN SETTINGS ================================ */
/* ========================================================================== */

// Ignore small joystick values so sticks center cleanly
const int DEADBAND = 5;

// Drivetrain speed selection: Up/Down = Levels 1-10 (10%-100%), R2/L2 = quick presets (70%/40%)
const int DRIVE_FAST_SPEED_LEVEL = 7; // 70%
const int DRIVE_SLOW_SPEED_LEVEL = 4; // 40%

// Double-tap Button A within this window (ms) to flip drivetrain forward/reverse direction
const int DRIVE_REVERSE_DOUBLE_CLICK_MS = 1000;

// ---- Anti-tip height-aware drivetrain settings ----
// Automatically caps max drive speed and softens acceleration/braking as the DR4B rises
// so a lighter chassis won't pitch or tip over while driving with the lift raised.
const double ANTITIP_START_HEIGHT_DEG     = 80.0;  // Below this height: normal full-speed driving
const double ANTITIP_MAX_HEIGHT_DEG       = 600.0; // At/above this height: full anti-tip protection
const double ANTITIP_MIN_SPEED_MULTIPLIER = 0.40;  // Max drive speed scales down to 40% at full height
const double DRIVE_SLEW_LOW_PCT_PER_SEC   = 500.0; // Brisk, smooth ramp when lift is down (~0.20s 0->100%)
const double DRIVE_SLEW_HIGH_PCT_PER_SEC  = 140.0; // Gentle anti-tip ramp when lift is high (~0.29s 0->40%)
const double DRIVE_BRAKE_SLEW_MULTIPLIER  = 1.25;  // Slightly faster (still smooth) decel when slowing down

/* ========================================================================== */
/* ===================== CLAW & ROTATION SETTINGS =========================== */
/* ========================================================================== */

// ---- Smart Ports ----
const int CLAW_MOTOR_PORT     = vex::PORT1;
const int ROTATION_MOTOR_PORT = vex::PORT10;

// ---- Direction corrections ----
const bool CLAW_MOTOR_REVERSED     = false;
const bool ROTATION_MOTOR_REVERSED = false;

// ---- Claw target positions & adaptive grip ----
const double CLAW_OPEN_TARGET_DEG  = 0.0;
const double CLAW_MAX_CLOSE_DEG    = 360.0; // Max motor rotation when closing empty
const bool   CLAW_STARTS_PRELOADED = true;  // Robot starts with DR4B lowered & claw closed around a preloaded cone
const bool   CLAW_STARTS_OPEN      = !CLAW_STARTS_PRELOADED;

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
const int    CLAW_PASSIVE_HOLD_TORQUE_PCT = 55;    // Cool V5 hold torque in Driver Control
const int    CLAW_WARM_HOLD_TORQUE_PCT    = 45;    // Reduced V5 hold torque when warm
const int    CLAW_EMPTY_HOLD_TORQUE_PCT   = 35;    // Light hold torque when closed empty
const int    CLAW_HOT_HOLD_TORQUE_PCT     = 45;    // Safe passive hold torque if claw motor gets hot

// Stronger 15-second autonomous claw lock so the preloaded cone never slips before the drop spot
const int    AUTON_CLAW_HOLD_TORQUE_PCT     = 80;  // Firm V5 hold lock during 15s auton (thermal guard still active)
const double AUTON_CLAW_RECINCH_SLIP_DEG    = 1.2; // Re-cinch immediately if jaws budge > 1.2 deg in auton
const int    AUTON_CLAW_RECINCH_COOLDOWN_MS = 350; // Fast recovery between bump re-cinches during 15s auton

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
const double         TARGET_TOLERANCE_DEG     = 2.0;
const int            MOVEMENT_TIMEOUT_MS      = 3500;
const int            CONTROL_LOOP_DELAY_MS    = 10;
const int            TELEMETRY_UPDATE_MS      = 200;
const int            MOTOR_MAX_TORQUE_PERCENT = 100;
const vex::brakeType TARGET_STOP_MODE         = vex::hold;
const vex::brakeType FAULT_STOP_MODE          = vex::brake;

/* ========================================================================== */
/* ===================== DR4B LIFT SETTINGS ================================= */
/* ========================================================================== */

// ---- Smart Ports ----
const int DR4B_LEFT_MOTOR_PORT  = vex::PORT16;
const int DR4B_RIGHT_MOTOR_PORT = vex::PORT6;

// ---- Direction corrections (Reversed so Up is Up and Down is Down) ----
const bool DR4B_LEFT_MOTOR_REVERSED  = false;
const bool DR4B_RIGHT_MOTOR_REVERSED = true;

// ---- Manual DR4B upper soft limit ----
const double DR4B_MAX_LIMIT_DEG = 650.0; // Soft upper ceiling for manual R1

// ---- Startup auto-homing & bottom-stop zeroing settings ----
const bool   DR4B_AUTO_HOME_AT_STARTUP    = false; // Disabled so match/driver starts immediately with zero delay
const double DR4B_HOMING_SPEED_PERCENT    = 30.0;  // Smooth downward speed to reach bottom stop bar
const double DR4B_HOMING_BOTTOM_SPEED_PCT = 26.0;  // Gentle cushion speed near physical bottom stop
const double DR4B_RESET_DOWN_SPEED_PCT    = 38.0;  // Controlled descent speed when resetting DR4B to bottom
const int    DR4B_HOMING_TORQUE_PERCENT   = 75;    // Strong enough to overcome fresh rubber bands evenly
const int    DR4B_HOMING_GRACE_MS         = 350;   // Spin-up grace period before checking for stop bar (startup)
const int    DR4B_HOMING_STALL_TIME_MS    = 250;   // Both motors must stay stopped this long to confirm stop bar
const int    DR4B_BOTTOM_STALL_GRACE_MS   = 160;   // Fast spin-up grace for Macro A / manual bottom-stop detect
const int    DR4B_BOTTOM_STALL_TIME_MS    = 160;   // Fast bottom-stop stall confirmation window (ms)
const double DR4B_HOMING_STALL_DEG        = 1.5;   // Max raw deg movement considered stopped against stop bar
const int    DR4B_HOMING_TIMEOUT_MS       = 8000;  // Plenty of time even when starting from full height
const int    DR4B_RESET_TIMEOUT_MS        = 3000;  // Safety timeout for Macro A reset descent to bottom

// ---- DR4B tuning (strong, smooth anti-jolt motion) ----
const double         DR4B_SYNC_KP                   = 0.20;
const double         DR4B_MANUAL_UP_SPEED_PERCENT   = 75.0;  // Strong, smooth manual up speed
const double         DR4B_MANUAL_DOWN_SPEED_PERCENT = 40.0;  // Controlled manual down speed
const double         DR4B_ACCEL_RATE_PCT_PER_SEC    = 260.0; // Responsive anti-jolt ramp (~0.29s 0->75%)
const double         DR4B_DECEL_RATE_PCT_PER_SEC    = 280.0; // Crisp stop cushion (~0.27s 75%->0)
const double         DR4B_SOFT_LIMIT_ZONE_DEG       = 70.0;  // Slows gently near top ceiling & bottom stop bar
const double         DR4B_SOFT_ZONE_MIN_SPEED_PCT   = 24.0;  // Strong enough to never struggle inside soft zone
const vex::brakeType DR4B_STOP_MODE                 = vex::hold;

/* ========================================================================== */
/* ===================== MACRO SETTINGS (EASY TUNING) ======================= */
/* ========================================================================== */

// ---- Macro Triggers ----
const int MACRO_XX_DOUBLE_CLICK_MS = 450; // Max ms between 1st & 2nd X tap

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

/* ---- Macro 2: Button A (COMMENTED OUT — Button A double-tap now reverses drivetrain) ----
// Bottom physical stop = 0.0 deg (auto-calibrated). Tune height/speeds cleanly below:
const double MACRO_PUSH_TARGET_HEIGHT_DEG = 235.0; // Target DR4B strike height from true 0 deg bottom (+25 deg / ~2-3 cm higher than 210)
const double MACRO_PUSH_LIFT_UP_PCT       = 58.0;  // Controlled, crisp upward lift speed (zero overshoot)
const double MACRO_PUSH_LIFT_DOWN_PCT     = 35.0;  // Controlled downward speed if starting above target
const double MACRO_PUSH_DRIVE_SPEED_PCT   = 62.0;  // Smooth forward strike/push speed (%)
const double MACRO_PUSH_DRIVE_INCHES      = 18.0;  // Max forward travel distance (inches)
const double MACRO_PUSH_ACCEL_PPS         = 300.0; // Smooth ramp so raised DR4B won't tip
const int    MACRO_PUSH_CONTACT_HOLD_MS   = 250;   // Extra ms to push after contacting the bar
const int    MACRO_PUSH_STALL_GRACE_MS    = 250;   // Spin-up grace before checking bar contact
const double MACRO_PUSH_STALL_DEG         = 2.0;   // Wheel deg movement threshold for bar contact
const int    MACRO_PUSH_STALL_WINDOW_MS   = 100;   // Contact confirmation window (ms)
const int    MACRO_PUSH_TIMEOUT_MS        = 2500;  // Hard safety timeout for forward push

// Post-strike backup back to original position ("not really fast, not slow")
const double MACRO_PUSH_BACKUP_SPEED_PCT    = 42.0;  // Moderate reverse speed (not too fast, not slow)
const double MACRO_PUSH_BACKUP_ACCEL_PPS    = 240.0; // Smooth reverse ramp while DR4B is raised (anti-tip)
const double MACRO_PUSH_BACKUP_MIN_INCHES   = 4.0;   // Min clearance backup if robot started right on the bar
const double MACRO_PUSH_BACKUP_EXTRA_INCHES = 0.0;   // Optional extra inches added to measured forward travel
const int    MACRO_PUSH_BACKUP_TIMEOUT_MS   = 2500;  // Hard safety timeout for reverse return
*/

// ---- Precision DR4B PID Tuning (Smooth, Zero-Overshoot, Zero-Hunting) ----
const double DR4B_PREC_KP                 = 0.65;  // Smooth proportional decel starting well before target
const double DR4B_PREC_KI                 = 0.25;  // Light integral trims residual gravity/load sag
const double DR4B_PREC_KD                 = 0.055; // Strong derivative damping prevents overshoot/bounce
const double DR4B_PREC_UP_FF_PCT          = 10.0;  // Upward gravity + friction feedforward (%)
const double DR4B_PREC_INTEGRAL_ZONE      = 25.0;  // Only integrate near target when moving slowly
const double DR4B_PREC_INTEGRAL_MAX_PCT   = 10.0;  // Anti-windup cap (%)
const double DR4B_PREC_MIN_UP_PCT         = 16.0;  // Gentle upward floor so lift lands cleanly without overshooting
const double DR4B_PREC_MIN_DOWN_PCT       = 12.0;  // Controlled minimum downward speed (%)
const double DR4B_PREC_MAX_UP_PCT         = 75.0;  // Max upward speed during precision lift (%)
const double DR4B_PREC_MAX_DOWN_PCT       = 42.0;  // Controlled downward speed during precision move (%)
const double DR4B_MACRO_ACCEL_PCT_PER_SEC = 340.0; // Smooth acceleration ramp on driver macro takeoff
const double DR4B_AUTON_ACCEL_PCT_PER_SEC = 230.0; // Extra-smooth DR4B acceleration in auton (no cone shake)
const double DR4B_AUTON_DECEL_PCT_PER_SEC = 380.0; // Smooth DR4B deceleration in auton (no velocity chatter)
const double DR4B_AUTON_START_UP_PCT      = 6.0;   // Gentle upward takeoff floor in auton (no sudden jolt)
const double DR4B_AUTON_START_DOWN_PCT    = 5.0;   // Gentle downward takeoff floor in auton
const double DR4B_PREC_TOLERANCE_DEG      = 6.0;   // Reliable landing band (~1 deg arm angle, zero hunting)
const int    DR4B_PREC_SETTLE_MS          = 30;    // Quick hold confirmation inside band
const int    DR4B_PREC_STALL_GRACE_MS     = 250;   // Spin-up grace before stall protection
const int    DR4B_PREC_STALL_TIME_MS      = 350;   // Stall confirmation window (ms)
const int    DR4B_PREC_TIMEOUT_MS         = 2500;  // Hard safety timeout

/* ========================================================================== */
/* ===================== AUTONOMOUS & IMU SETTINGS ========================== */
/* ========================================================================== */

// ---- Inertial Sensor (IMU) ----
const int    INERTIAL_SENSOR_PORT     = vex::PORT5; // Mount flat & rigid on main chassis
const double IMU_ROTATION_SIGN        = 1.0;        // Flip to -1.0 ONLY if IMU is mounted upside-down
const int    IMU_CALIBRATE_TIMEOUT_MS = 3500;       // Max wait during pre_auton calibration

// ---- Master Auton Speed Scale (0.50 = half speed, 0.92 = fast match pace, 1.00 = full match speed) ----
const double AUTON_SPEED_SCALE = 0.92;

// ---- Drivetrain Distance & Turn Calibration ----
const double CM_PER_INCH                = 2.54;
const double AUTON_DRIVE_DISTANCE_SCALE = 1.00; // Tune if actual cm != commanded cm (e.g. 50.0 / measured_cm)
const double AUTON_TRACK_WIDTH_IN       = 12.5; // Fallback ONLY if IMU is unplugged (wheel-to-wheel width)
const double AUTON_ENCODER_TURN_SCALE   = 1.00; // Fallback ONLY if IMU is unplugged

// ---- Straight Drive PID & Heading-Hold Tuning (Smooth, Zero-Jerk) ----
const double AUTON_DRIVE_DEFAULT_SPEED   = 58.0 * AUTON_SPEED_SCALE; // Smooth, fast match drive speed (%)
const double AUTON_DRIVE_KP              = 0.42;  // Smooth distance deceleration gain (% per motor deg remaining)
const double AUTON_DRIVE_KD              = 0.032; // Damping gain to prevent distance overshoot
const double AUTON_DRIVE_MIN_SPEED_PCT   = 10.0;  // Soft landing floor so brake stop never jerks the robot
const double AUTON_DRIVE_START_PCT       = 6.0;   // Gentle initial takeoff speed before slewing up
const double AUTON_DRIVE_ACCEL_LOW_PPS   = 260.0; // Smooth drive accel when DR4B is low (% per sec)
const double AUTON_DRIVE_ACCEL_HIGH_PPS  = 120.0; // Extra-gentle anti-tip drive accel when DR4B is high
const double AUTON_DRIVE_DECEL_MULT      = 1.65;  // Smooth decel slew multiplier (eliminates D-term chatter)
const double AUTON_DRIVE_TOLERANCE_DEG   = 5.0;   // Finish tolerance (~0.45 cm on 4" wheels)
const int    AUTON_DRIVE_SETTLE_MS       = 40;    // Clean brake settle before next command
const int    AUTON_DRIVE_TIMEOUT_MS      = 6000;  // Safety timeout per drive move
const double AUTON_DRIVE_HEADING_KP      = 1.50;  // IMU heading-lock gain (% per deg drift)
const double AUTON_DRIVE_MAX_STEER_TRIM  = 16.0;  // Max steering correction (%)
const double AUTON_DRIVE_STEER_SLEW_PPS  = 140.0; // Smooth steering trim slew (% per sec)
const int    AUTON_DRIVE_STALL_GRACE_MS  = 300;   // Spin-up grace before obstacle stall check
const int    AUTON_DRIVE_STALL_WINDOW_MS = 250;   // Stall confirmation window (ms)
const double AUTON_DRIVE_STALL_DEG       = 2.0;   // Min wheel deg moved per window

// ---- IMU Turn PID Tuning (Smooth, Zero-Whip) ----
const double AUTON_TURN_DEFAULT_SPEED    = 46.0 * AUTON_SPEED_SCALE; // Smooth, controlled turn speed (%)
const double AUTON_TURN_KP               = 0.60;  // Proportional turn gain (% per deg error)
const double AUTON_TURN_KI               = 1.80;  // Integral smoothly overcomes tile scrub on small trims
const double AUTON_TURN_KD               = 0.055; // Derivative damping prevents turn overshoot
const double AUTON_TURN_INTEGRAL_ZONE    = 10.0;  // Only integrate inside +/-10 deg of target
const double AUTON_TURN_INTEGRAL_MAX_PCT = 12.0;  // Anti-windup cap (%)
const double AUTON_TURN_MIN_SPEED_PCT    = 11.0;  // Gentle minimum turn floor (I-term adds smoothly if sticky)
const double AUTON_TURN_START_PCT        = 5.0;   // Soft initial turn takeoff (eliminates rotational snap)
const double AUTON_TURN_ACCEL_PPS        = 220.0; // Smooth turn takeoff ramp (% per sec)
const double AUTON_TURN_DECEL_PPS        = 360.0; // Smooth turn decel ramp (% per sec)
const double AUTON_TURN_TOLERANCE_DEG    = 1.2;   // Target heading band (+/-1.2 deg)
const int    AUTON_TURN_SETTLE_MS        = 45;    // Hold inside band before continuing
const int    AUTON_TURN_TIMEOUT_MS       = 3500;  // Safety timeout per turn

// ---- High-Accuracy Realignment & Safe Drop-Spot Guard ----
const double AUTON_REALIGN_HEADING_TOL_DEG = 0.8;  // Tight +/-0.8 deg heading lock during realignment
const double AUTON_REALIGN_DRIVE_TOL_DEG   = 3.5;  // Tight ~0.3 cm start-line tolerance during realignment
const double AUTON_REALIGN_DRIVE_SPEED_PCT = 36.0; // Controlled speed when returning to starting line
const double AUTON_REALIGN_TURN_SPEED_PCT  = 34.0; // Controlled speed for precise heading realignment
const double AUTON_DROP_MAX_POS_ERR_CM     = 6.0;  // Refuse to open claw if > 6 cm off drop distance
const double AUTON_DROP_MAX_HEADING_ERR    = 6.0;  // Refuse to open claw if > 6 deg off drop heading
const double AUTON_DROP_MAX_LIFT_ERR_DEG   = 15.0; // Refuse to open claw if DR4B didn't reach drop height
const int    AUTON_PRE_DROP_SETTLE_MS      = 60;   // Steady pause before opening claw at the drop spot

// ---- Auton DR4B Lift Speeds ----
const double AUTON_LIFT_UP_SPEED_PCT   = DR4B_PREC_MAX_UP_PCT * AUTON_SPEED_SCALE;
const double AUTON_LIFT_DOWN_SPEED_PCT = DR4B_PREC_MAX_DOWN_PCT * AUTON_SPEED_SCALE;
const int    AUTON_LIFT_TIMEOUT_MS     = 4000; // Safety timeout per auton lift move
