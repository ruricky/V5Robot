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
/*      A (double-tap) : Reverse Drivetrain Direction (within 1.0s)           */
/*      Y / B          : Wrist Toggle (0 <-> 180 deg) / Wrist Home (0 deg)    */
/*      Left / Right   : Smooth Manual Wrist Rotation                         */
/*----------------------------------------------------------------------------*/
#include "vex.h"
#include "robot_settings.h"
#include "robot_config.h"
#include "drivetrain.h"
#include "claw.h"
#include "dr4b.h"
#include "robot_macros.h"
#include "telemetry.h"
#include "autonomous.h"

using namespace vex;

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

    // Brief settle so Smart Port motors finish booting before checking/zeroing encoders
    wait(150, msec);

    // 3. Verify connected devices and zero encoders (no motor motion while disabled)
    if (!allDevicesInstalled()) {
        devicesReadyOnBoot = false;
        showMissingDevices();
    } else {
        devicesReadyOnBoot = true;
        clawNeedsFullOpen  = CLAW_STARTS_PRELOADED;
        clawState.setAtFirst(CLAW_STARTS_OPEN);
        // Zero claw encoder at startup position; if preloaded, first open finds & re-zeros the physical open stop.
        ClawMotor.setPosition(0.0, degrees);
        RotationMotor.setPosition(
            initialSensorPosition(ROTATION_HOME_TARGET_DEG,
                                  ROTATION_TURNED_TARGET_DEG,
                                  ROTATION_STARTS_HOME),
            degrees);
        // DR4B starts lowered down: zero hardware + software offsets after brief bus settle
        Dr4bLeftMotor.setPosition(0.0, degrees);
        Dr4bRightMotor.setPosition(0.0, degrees);
        wait(20, msec);
        zeroDr4bHere();
        dr4bBottomConfirmed      = false;
        dr4bInitializedInSession = false;
        if (!DR4B_AUTO_HOME_AT_STARTUP) {
            dr4bHomed = true;
        }

        drawBrainArtBackdrop();

        // 4. Start Port 5 Inertial Sensor calibration immediately (non-blocking start)
        imuCalibrated = false;
        if (InertialSensor.installed()) {
            InertialSensor.calibrate();
        }
    }
}

void finishImuCalibration() {
    if (!devicesReadyOnBoot || !InertialSensor.installed()) {
        return;
    }

    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.setFillColor("#D97706");
    Brain.Screen.drawRectangle(4, 4, 472, 42);
    Brain.Screen.setFont(fontType::mono30);
    Brain.Screen.setPenColor("#FFFFFF");
    Brain.Screen.printAt(22, 34, false, "IMU CALIBRATING... WAIT");
    Brain.Screen.setFont(fontType::mono20);

    const double calStartMs = Brain.Timer.time(msec);
    while (InertialSensor.isCalibrating() &&
           (Brain.Timer.time(msec) - calStartMs) < IMU_CALIBRATE_TIMEOUT_MS) {
        wait(20, msec);
    }
    if (!autonActive) {
        InertialSensor.setRotation(0.0, degrees);
        InertialSensor.setHeading(0.0, degrees);
        imuCalibrated = !InertialSensor.isCalibrating();
    }
    drawNormalBrainHeader();
    showBrainTelemetry();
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
    resetDriveDirection();
    resetClawGripState();
    resetMacroState();
    restoreDriveCoastMode();

    // Ensure clean handoff from 15s Autonomous even if auton was cut off mid-move
    ClawMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    RotationMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bLeftMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    Dr4bRightMotor.setMaxTorque(MOTOR_MAX_TORQUE_PERCENT, percent);
    stopDr4b(DR4B_STOP_MODE);
    ClawMotor.stop(TARGET_STOP_MODE);
    RotationMotor.stop(brake);

    lastCtrlAlertLevel    = 0;
    lastCtrlAlertLabel    = "";
    lastCtrlAlertTempInt  = -1;

    // Brief settle so Smart Port motors and encoders are fully initialized on boot
    wait(60, msec);

    // On fresh Driver Control start (when Autonomous didn't run first), guarantee clean 0.0 deg
    // software zero so Smart Port boot timing can never leave the DR4B at a random offset.
    if (!dr4bInitializedInSession && dr4bDevicesInstalled()) {
        zeroDr4bHere();
        dr4bBottomConfirmed      = false;
        dr4bInitializedInSession = true;
        stopDr4b(DR4B_STOP_MODE);
    }

    Controller1.Screen.clearScreen();

    // Auto-home DR4B all the way down to physical bottom stop bar once Driver Control starts
    // (Pressing R1 or L1 immediately cancels homing so driver always has priority)
    if (!dr4bHomed && dr4bDevicesInstalled()) {
        homeDr4bAtStartup();
    } else {
        showControllerLine(1, "DR4B: READY");
    }

    if (clawState.isAtFirst()) {
        showControllerLine(2, "Claw: OPEN (0d)");
    } else if (clawNeedsFullOpen) {
        showControllerLine(2, "Claw: PRELOAD");
    } else {
        showControllerLine(2, "Claw: GRIPPED");
    }
    updateSpeedDisplay();

    const double loopDtSec = 0.02; // 20 ms loop tick

    // Manual L1 bottom-stop auto-zero state (prevents encoders going negative or grinding stop bar)
    double manualDownStartMs       = 0.0;
    double manualDownCheckMs       = 0.0;
    double manualDownLastLeftRaw   = 0.0;
    double manualDownLastRightRaw  = 0.0;
    bool   manualDownWasPressed    = false;
    bool   manualDownBottomLatched = false;

    // Master Driver Control Loop
    while (true) {
        enforceDr4bBottomFloor();
        const double dr4bPosDeg = getDr4bPositionDeg();

        // --- Anti-Tip Height-Aware Drivetrain Logic ---
        // Yields cleanly while a macro is driving the wheels (L1/R1 aborts any macro instantly)
        if (!driveIsMacroActive) {
            const double userScaleFactor  = driveSpeedPercent / 100.0;
            const double antiTipSpeedMult = getAntiTipDriveMultiplier(dr4bPosDeg);
            const double effectiveScale   = userScaleFactor * antiTipSpeedMult;

            const int rawLeft  = applyDeadband(Controller1.Axis3.value());
            const int rawRight = applyDeadband(Controller1.Axis2.value());

            // When driveReversed is active (double-tap A), flip front/back of tank drive
            // (negate & swap sides so forward drives the opposite way and turns stay natural).
            const double targetLeft  = (driveReversed ? -rawRight : rawLeft)  * effectiveScale;
            const double targetRight = (driveReversed ? -rawLeft  : rawRight) * effectiveScale;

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
                manualDownWasPressed    = false;
                manualDownBottomLatched = false;
                double upSpeed = DR4B_MANUAL_UP_SPEED_PERCENT;
                const double distToTop = DR4B_MAX_LIMIT_DEG - dr4bPosDeg;
                if (distToTop < DR4B_SOFT_LIMIT_ZONE_DEG) {
                    const double ratio = clampPercent(distToTop / DR4B_SOFT_LIMIT_ZONE_DEG, 0.0, 1.0);
                    upSpeed = DR4B_SOFT_ZONE_MIN_SPEED_PCT +
                              ratio * (DR4B_MANUAL_UP_SPEED_PERCENT - DR4B_SOFT_ZONE_MIN_SPEED_PCT);
                }
                targetDr4bPct = upSpeed;
            } else if (downPressed && !upPressed) {
                const double nowMs       = Brain.Timer.time(msec);
                const double curLeftRaw  = Dr4bLeftMotor.position(degrees);
                const double curRightRaw = Dr4bRightMotor.position(degrees);

                if (!manualDownWasPressed) {
                    manualDownWasPressed    = true;
                    manualDownBottomLatched = false;
                    manualDownStartMs       = nowMs;
                    manualDownCheckMs       = nowMs;
                    manualDownLastLeftRaw   = curLeftRaw;
                    manualDownLastRightRaw  = curRightRaw;
                }

                if (!manualDownBottomLatched) {
                    if (nowMs - manualDownStartMs < DR4B_BOTTOM_STALL_GRACE_MS) {
                        manualDownLastLeftRaw  = curLeftRaw;
                        manualDownLastRightRaw = curRightRaw;
                        manualDownCheckMs      = nowMs;
                    } else if (nowMs - manualDownCheckMs >= DR4B_BOTTOM_STALL_TIME_MS) {
                        const double movedL = curLeftRaw  - manualDownLastLeftRaw;
                        const double movedR = curRightRaw - manualDownLastRightRaw;
                        const double absL   = (movedL < 0.0) ? -movedL : movedL;
                        const double absR   = (movedR < 0.0) ? -movedR : movedR;

                        if (absL < DR4B_HOMING_STALL_DEG && absR < DR4B_HOMING_STALL_DEG) {
                            // Seated firmly on physical bottom stop: re-zero cleanly and stop pushing
                            zeroDr4bHere();
                            dr4bBottomConfirmed     = true;
                            manualDownBottomLatched = true;
                        } else {
                            manualDownLastLeftRaw  = curLeftRaw;
                            manualDownLastRightRaw = curRightRaw;
                            manualDownCheckMs      = nowMs;
                        }
                    }

                    if (!manualDownBottomLatched) {
                        double downSpeed = DR4B_MANUAL_DOWN_SPEED_PERCENT;
                        if (dr4bPosDeg < DR4B_SOFT_LIMIT_ZONE_DEG) {
                            const double ratio = clampPercent(dr4bPosDeg / DR4B_SOFT_LIMIT_ZONE_DEG, 0.0, 1.0);
                            downSpeed = DR4B_SOFT_ZONE_MIN_SPEED_PCT +
                                        ratio * (DR4B_MANUAL_DOWN_SPEED_PERCENT - DR4B_SOFT_ZONE_MIN_SPEED_PCT);
                        }
                        targetDr4bPct = -downSpeed;
                    }
                }
            } else {
                manualDownWasPressed    = false;
                manualDownBottomLatched = false;
            }

            updateDr4bSmoothOutput(targetDr4bPct, loopDtSec);
        } else {
            manualDownWasPressed    = false;
            manualDownBottomLatched = false;
        }

        // Sleep 20 ms per official VEX Competition Template to prevent starving VEXos tasks
        wait(20, msec);
    }
}

/*---------------------------------------------------------------------------*/
/*                                   Main                                    */
/*---------------------------------------------------------------------------*/
int main() {
    // Keep persistent background tasks (macroTask) alive across Autonomous -> Driver transition,
    // while automatically stopping the autonomous task when switching to Driver Control.
    Competition.bStopTasksBetweenModes    = true;
    Competition.bStopAllTasksBetweenModes = false;

    // Run fast non-blocking hardware setup & start IMU calibration immediately
    pre_auton();

    // Register competition callbacks IMMEDIATELY (before waiting on IMU calibration) so
    // Field Control and Controller Timed Run countdowns never miss autonomous() or usercontrol().
    Competition.autonomous(autonomous);
    Competition.drivercontrol(usercontrol);

    // Bind driver control button callbacks once (all guarded by canRunDriverControl())
    CLAW_TOGGLE_BUTTON.pressed(onClawXPressed);
    DRIVE_REVERSE_BUTTON.pressed(onDriveReverseAPressed);
    // MACRO_PUSH_BUTTON.pressed(onPushMacroAPressed); // Commented out (Macro A disabled)
    ROTATION_TOGGLE_BUTTON.pressed(toggleRotation);
    ROTATION_HOME_BUTTON.pressed(rotateToHome);
    SPEED_UP_BUTTON.pressed(increaseSpeed);
    SPEED_DOWN_BUTTON.pressed(decreaseSpeed);
    SPEED_FAST_BUTTON.pressed(setDriveSpeedFast);
    SPEED_SLOW_BUTTON.pressed(setDriveSpeedSlow);

    // Launch single persistent worker task for claw toggles and macros
    vex::task macroTask(macroWorkerTask);

    // Finish Port 5 IMU calibration while stationary (autonBegin() also waits if auton starts early)
    finishImuCalibration();
    if (devicesReadyOnBoot && !InertialSensor.installed()) {
        showBrainTelemetry();
    }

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
