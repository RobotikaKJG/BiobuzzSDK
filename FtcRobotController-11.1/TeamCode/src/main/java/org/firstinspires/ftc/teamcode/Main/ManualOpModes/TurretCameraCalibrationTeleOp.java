package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalCameraCalibration;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalCameraPreview;
import org.firstinspires.ftc.teamcode.HardwareInterface.Servo.ServoConstants;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.Dependencies;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Subsystems.Drivebase.Drivebase;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeConstants;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretSweepMeasurement;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;

/** Camera and turret checks with driver-operated drive and calibration shots. */
@TeleOp(name = "Turret Camera Calibration", group = "Tuning")
public final class TurretCameraCalibrationTeleOp extends LinearOpMode {
    private static final int RED_FIRST_TAG = 34;
    private static final double START_X_IN = 58.4;
    private static final double START_Y_IN = 133.0;
    private static final double START_HEADING_DEG = 270.0;
    // Nominal Pedro coordinates of the raised Red Audience CELL opening.
    private static final double RED_GOAL_X_IN = 58.0;
    private static final double RED_GOAL_Y_IN = 55.0;
    private static final double JOG_DEGREES = 5;
    private static final long BASELINE_QUIET_NS = 800_000_000L;
    private static final long AUTO_AIM_SETTLE_NS = 550_000_000L;
    private static final double DRIVE_POWER = 1.0;
    private static final double MOVING_FLIGHT_SEC = 0.52;
    private static final double MOVING_LOOK_AHEAD_SEC = 0.18;
    private static final long TRACKING_COMMAND_INTERVAL_NS = 50_000_000L;
    private static final double TRACKING_COMMAND_DEADBAND_DEG = 0.65;
    private static final long MAX_MOVING_FRAME_AGE_NS = 150_000_000L;
    private static final double BATCH_MAX_AIM_ERROR_DEG = 2.5;
    private static final double STICK_DEADBAND = 0.06;
    private static final double RPM_STEP = 25.0;
    private static final double MAX_RPM = 6000.0;
    private static final long AUTO_LOG_INTERVAL_NS = 100_000_000L;
    private static final String EMPTY_AUTO_LOG_FIELDS = ",,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,";
    private static final boolean BALL_SENSORS_PRESENT = false;

    @Override
    public void runOpMode() throws InterruptedException {
        addControlHelp();
        telemetry.addLine("Red goal tags: 34-37");
        telemetry.addLine("Timed auto batches | Pre-spin with Left Trigger");
        telemetry.addLine("Full drive power | Odometry tracking with Limelight corrections");
        telemetry.addData("Pedro start", "X %.1f in | Y %.1f in | %.0f deg",
                START_X_IN, START_Y_IN, START_HEADING_DEG);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        GlobalVariables.isAutonomous = false;
        GlobalVariables.alliance = Alliance.Red;
        Dependencies dependencies = new Dependencies(hardwareMap, gamepad1, gamepad2, telemetry);
        dependencies.pedroLocalizer.setPose(new Pose(
                START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG)));
        dependencies.automaticShootController.reset(false);
        MotorControl motors = dependencies.motorControl;
        motors.setMotorSpeed(MotorConstants.all, 0);
        motors.setMotors(MotorConstants.all);
        dependencies.servoControl.setServoStartPos();
        dependencies.sensorControl.initLimelight(3);

        double angleScale = OuttakeConstants.turretGearRatio * OuttakeConstants.turretServoTravel;
        double direction = OuttakeConstants.turretDirection;
        if (!Double.isFinite(angleScale) || angleScale <= 0
                || !Double.isFinite(direction) || Math.abs(direction) != 1) {
            telemetry.addLine("Invalid turret gearing, travel or direction; movement unavailable");
            telemetry.update();
            return;
        }
        double rightLimit = servoForAngle(OuttakeConstants.turretLimitRight, angleScale, direction);
        double leftLimit = servoForAngle(OuttakeConstants.turretLimitLeft, angleScale, direction);
        double minimum = Math.max(OuttakeConstants.turretServoMin, Math.min(rightLimit, leftLimit));
        double maximum = Math.min(OuttakeConstants.turretServoMax, Math.max(rightLimit, leftLimit));
        if (!Double.isFinite(minimum) || !Double.isFinite(maximum) || minimum >= maximum) {
            telemetry.addLine("Invalid turret travel limits; movement unavailable");
            telemetry.update();
            return;
        }

        double position = clamp(OuttakeConstants.getTurretStartPos(), minimum, maximum);
        boolean previousLeft = gamepad1.dpad_left;
        boolean previousRight = gamepad1.dpad_right;
        boolean previousTriangle = gamepad1.triangle;
        boolean previousCircle = gamepad1.circle;
        boolean previousUp = gamepad1.dpad_up;
        boolean previousDown = gamepad1.dpad_down;
        boolean previousSquare = gamepad1.square;
        boolean previousCross = gamepad1.cross;
        boolean previousSpin = gamepad1.left_trigger > 0.5;
        boolean flywheelEnabled = false;
        boolean latchOpen = false;
        double[] recordedRpm = AutomaticShootConfig.rpm;
        double initialRpm = recordedRpm != null && recordedRpm.length > 0
                && Double.isFinite(recordedRpm[0]) && recordedRpm[0] > 0
                ? recordedRpm[0] : OuttakeConstants.outtakeRpm;
        double selectedRpm = Double.isFinite(initialRpm) ? clamp(initialRpm, 0, MAX_RPM) : 0;
        Drivebase drivebase = dependencies.createDrivebase();
        Gamepad input = new Gamepad();
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(BALL_SENSORS_PRESENT);
        TurretSweepMeasurement sweep = new TurretSweepMeasurement();
        TurretSweepMeasurement.QuietBaseline baseline = new TurretSweepMeasurement.QuietBaseline();
        TurretCalibrationAimGate autoAimGate = new TurretCalibrationAimGate();
        TurretCalibrationShotRange shotRange = new TurretCalibrationShotRange();
        TurretCalibrationRpmGate autoRpmGate = new TurretCalibrationRpmGate();
        TurretCalibrationRpmTrim rpmTrim = new TurretCalibrationRpmTrim();
        TurretCalibrationStillness autoStillness = new TurretCalibrationStillness();
        TurretCalibrationMovingAim movingAim = new TurretCalibrationMovingAim();
        TurretCalibrationPoseHistory motionHistory = new TurretCalibrationPoseHistory();
        TurretCalibrationTracking turretTracking = new TurretCalibrationTracking();
        TurretCalibrationHeadingHistory turretHeadingHistory = new TurretCalibrationHeadingHistory();
        TurretCalibrationFieldGoal fieldGoal = new TurretCalibrationFieldGoal();
        GoalCameraCalibration.Mount trackingMount = null;
        ShotObservation shotObservation = null;
        TurretSweepMeasurement.Result measured = null;
        boolean measuring = false;
        double lastFrameTimestamp = Double.NaN;
        long lastCommandNs = System.nanoTime();
        double previousCorrectionDeg = 0;
        long lastDriveCommandNs = lastCommandNs - BASELINE_QUIET_NS;
        long latchLockedNs = lastCommandNs;
        long lastTelemetryNs = 0;
        long lastLogHeartbeatNs = 0;
        long lastAutoLogNs = 0;
        String movement = "Waiting for a deliberate turret command";
        String autoShotStatus = "Press Cross to enable";
        String previousAutoStatus = "";
        int previousAutoFlags = -1;
        File logDir = new File(AppUtil.ROBOT_DATA_DIR, "calibration-logs");
        PrintWriter log = null;
        String logStatus;
        try {
            if (!logDir.isDirectory() && !logDir.mkdirs()) throw new IOException("Cannot create log directory");
            File file = new File(logDir, "turret-camera-" + System.currentTimeMillis() + ".csv");
            log = new PrintWriter(new FileWriter(file));
            log.println("event,monotonic_ns,capture_ns,camera_timestamp,valid,tags,range_cm,height_cm,bearing_deg,disagreement_cm,servo,observed_travel_deg,degrees_per_servo_unit,time95_sec,effective_deg_sec,final_spread_deg,row_reference_valid,row_bearing_deg,preview_status,"
                    + "auto_enabled,chassis_ready,aim_ready,rpm_ready,transfer_ball,intake_ball,latch_open,intake_on,transfer_requested,transfer_on,selected_rpm,motor_rpm_1,motor_rpm_2,chassis_vx_in_sec,chassis_vy_in_sec,chassis_omega_rad_sec,auto_status,commanded_rpm,ball_sensors_present,rpm_trim_settled,aim_row_hold,"
                    + "moving_requested,moving_motion_ready,moving_error_deg,moving_equivalent_range_cm,"
                    + "moving_turret_yaw_deg,moving_command_servo,row_axis_deg,"
                    + "transfer_velocity_ticks_sec,transfer_current_amps,stationary_range_status,accepted_goal_age_ms,"
                    + "pinpoint_x_in,pinpoint_y_in,pinpoint_heading_deg,strafe_stick,turn_stick");
            log.flush();
            logStatus = file.getAbsolutePath();
        } catch (IOException error) {
            logStatus = "Logging unavailable: " + error.getMessage();
        }

        try {
            while (opModeIsActive()) {
                input.copy(gamepad1);
                input.left_stick_x = applyDeadband(input.left_stick_x);
                input.left_stick_y = applyDeadband(input.left_stick_y);
                input.right_stick_x = applyDeadband(input.right_stick_x);
                boolean driving = input.left_stick_x != 0 || input.left_stick_y != 0 || input.right_stick_x != 0;
                if (driving) lastDriveCommandNs = System.nanoTime();

                boolean spin = input.left_trigger > 0.5;
                boolean shootHeld = input.right_trigger > 0.5;
                boolean spinPressed = spin && !previousSpin;
                boolean autoWasActive = feed.isAutoShotActive();
                boolean batchWasFeeding = feed.isTimedBatchRunning();
                boolean hasFedWithOpenLatch = feed.hasFedWithOpenLatch();
                boolean trianglePressed = input.triangle && !previousTriangle;
                boolean latchToggle = trianglePressed && !input.left_bumper;
                boolean loadToggle = input.square && !previousSquare;
                boolean crossPressed = input.cross && !previousCross;
                boolean autoToggle = spinPressed ? autoWasActive
                        : crossPressed && !latchToggle && !loadToggle;
                if (spinPressed) flywheelEnabled = !autoWasActive && !flywheelEnabled;
                if (!shootHeld && !autoWasActive && !autoToggle) {
                    int rpmSteps = (input.dpad_up && !previousUp ? 1 : 0)
                            - (input.dpad_down && !previousDown ? 1 : 0);
                    selectedRpm = clamp(selectedRpm + rpmSteps * RPM_STEP, 0, MAX_RPM);
                }
                previousSpin = spin;
                previousUp = input.dpad_up;
                previousDown = input.dpad_down;
                previousSquare = input.square;
                previousCross = input.cross;

                boolean autoControlsAllowed = (autoWasActive || autoToggle) && !input.left_bumper
                        && !spinPressed && !loadToggle && !latchToggle && !shootHeld;
                boolean preSpinning = flywheelEnabled && !autoWasActive && !input.left_bumper
                        && !latchOpen && !shootHeld;
                Pose chassisVelocity = readChassisVelocity(dependencies);
                long motionSampleNs = System.nanoTime();
                double chassisVx = chassisVelocity == null ? Double.NaN : chassisVelocity.getX();
                double chassisVy = chassisVelocity == null ? Double.NaN : chassisVelocity.getY();
                double chassisOmega = chassisVelocity == null ? Double.NaN : chassisVelocity.getHeading();
                double chassisSpeed = Math.hypot(chassisVx, chassisVy);
                Pose chassisPose = chassisVelocity == null ? null : dependencies.pedroLocalizer.getPose();
                boolean motionValid = chassisPose != null && Double.isFinite(chassisPose.getX())
                        && Double.isFinite(chassisPose.getY()) && Double.isFinite(chassisPose.getHeading())
                        && Double.isFinite(chassisSpeed) && Double.isFinite(chassisOmega);
                GoalCameraCalibration.Mount mount = GoalCameraCalibration.getNumericalMount();
                boolean trackingAvailable = motionValid && mount != null && mount.cameraOnTurret;
                if (!trackingAvailable || !mount.sameAs(trackingMount)) {
                    motionHistory.reset();
                    turretTracking.reset();
                    turretHeadingHistory.reset();
                    fieldGoal.reset();
                    shotObservation = null;
                }
                trackingMount = mount;
                if (trackingAvailable) motionHistory.add(
                        motionSampleNs, chassisPose.getX(), chassisPose.getY(), chassisPose.getHeading());
                boolean quietChassis = motionSampleNs - lastDriveCommandNs >= BASELINE_QUIET_NS;
                boolean stationaryReady = autoStillness.update(motionSampleNs,
                        motionValid && quietChassis && !driving, chassisVx, chassisVy, chassisOmega);
                boolean movingRequested = autoControlsAllowed && !stationaryReady;
                boolean movingMotionReady = movingRequested && motionValid;
                boolean canAutoShoot = autoControlsAllowed && (stationaryReady || movingMotionReady);
                boolean autoAiming = autoWasActive && canAutoShoot && !autoToggle
                        && !loadToggle && !latchToggle && !shootHeld;
                boolean stationaryAiming = autoAiming && stationaryReady;
                boolean movingAiming = autoAiming && movingMotionReady;
                boolean trackStationaryShot = stationaryAiming || (preSpinning && stationaryReady);

                LLResult frame = dependencies.sensorControl.limelightResult();
                GoalCameraPreview.Result preview = dependencies.sensorControl
                        .getGoalCameraCalibrationPreview(frame, RED_FIRST_TAG);
                double timestamp = frame == null ? Double.NaN : frame.getTimestamp();
                boolean newFrame = Double.isFinite(timestamp) && timestamp != lastFrameTimestamp;
                if (newFrame) lastFrameTimestamp = timestamp;
                long now = System.nanoTime();
                long captureNs = preview.valid || preview.rowReferenceValid
                        ? now - Math.round((frame.getStaleness() + frame.getCaptureLatency()
                        + frame.getTargetingLatency()) * 1_000_000) : 0;
                long earliestAutoCaptureNs = Math.max(lastCommandNs + AUTO_AIM_SETTLE_NS,
                        lastDriveCommandNs + BASELINE_QUIET_NS);
                if (newFrame && trackingAvailable) {
                    TurretCalibrationPoseHistory.Sample capturedPose = motionHistory.at(captureNs);
                    double settledYaw = captureNs - lastCommandNs >= AUTO_AIM_SETTLE_NS
                            ? turretYaw(position, angleScale, direction) : Double.NaN;
                    double observedYaw = capturedPose != null && Double.isFinite(preview.rowAxisDeg)
                            ? turretTracking.observe(captureNs, capturedPose.headingRad, settledYaw, preview.rowAxisDeg)
                            : Double.NaN;
                    if (capturedPose != null) {
                        turretHeadingHistory.add(captureNs, capturedPose.headingRad + observedYaw);
                    }
                    double captureYaw = Double.isFinite(settledYaw) ? settledYaw : observedYaw;
                    // A settled turret can use an opening without a full tag row. In flight,
                    // the row supplies the turret's capture-time yaw.
                    ShotObservation candidate = preview.valid && capturedPose != null && Double.isFinite(captureYaw)
                            && mount.sameAs(GoalCameraCalibration.getNumericalMount())
                            ? ShotObservation.from(captureNs, capturedPose, captureYaw, preview, mount) : null;
                    boolean accepted = candidate != null
                            && fieldGoal.observe(captureNs, candidate.goalX, candidate.goalY);
                    shotObservation = accepted ? candidate : null;
                }
                boolean confirmedOpening = preview.valid && shotObservation != null
                        && shotObservation.captureNs == fieldGoal.getLastAcceptedCaptureNs();
                boolean usableAutoRow = preview.rowReferenceValid && (confirmedOpening || preview.tagsUsed == 0);
                boolean autoAimReady = autoAimGate.update(now, trackStationaryShot, confirmedOpening, newFrame,
                        preview.bearingDeg, captureNs, earliestAutoCaptureNs, usableAutoRow, preview.rowBearingDeg);
                shotRange.observeStationary(trackStationaryShot, newFrame, confirmedOpening, captureNs,
                        preview.horizontalRangeIn, preview.openingHeightIn);

                double observedWorldHeading = movingAiming ? turretHeadingHistory.estimate(now) : Double.NaN;
                double currentHeading = headingAt(chassisPose, now, motionSampleNs, chassisOmega);
                double estimatedTurretYaw = Double.isFinite(observedWorldHeading)
                        ? observedWorldHeading - currentHeading : Double.NaN;
                TurretCalibrationMovingShot.Solution movingShot = movingAiming
                        ? solveMeasuredShot(shotObservation, now, motionSampleNs, chassisPose,
                                currentHeading, estimatedTurretYaw, chassisVx, chassisVy, chassisOmega) : null;
                boolean movingInRange = isMovingRangeValid(shotObservation, movingShot);
                boolean hasCameraGoal = fieldGoal.hasGoal();
                double trackingGoalX = hasCameraGoal ? fieldGoal.getXIn() : RED_GOAL_X_IN;
                double trackingGoalY = hasCameraGoal ? fieldGoal.getYIn() : RED_GOAL_Y_IN;
                double trackingCommandPosition = autoAiming && trackingAvailable
                        ? trackingPosition(trackingGoalX, trackingGoalY, mount, now, motionSampleNs, chassisPose,
                                stationaryReady, chassisVx, chassisVy, chassisOmega, angleScale, direction)
                        : Double.NaN;
                boolean trackingWithinTravel = trackingCommandPosition >= minimum && trackingCommandPosition <= maximum;
                boolean movingWithinTravel = trackingWithinTravel
                        && isShotWithinTravel(movingShot, estimatedTurretYaw, angleScale, direction, minimum, maximum);
                boolean movingShotAllowed = movingInRange && movingWithinTravel
                        && selectedRpm == TurretCalibrationShotRange.RPM
                        && Double.isFinite(observedWorldHeading);
                boolean movingAimReady = movingAim.update(now, movingShotAllowed, newFrame && confirmedOpening,
                        shotObservation != null ? shotObservation.captureNs : 0,
                        movingShotAllowed ? movingShot.residualDeg : Double.NaN);
                if (!quietChassis) {
                    baseline.reset();
                    if (measuring) {
                        measuring = false;
                        movement = "Measurement cancelled: chassis drive commanded";
                        writeLog(log, "measurement-cancelled", now, captureNs, timestamp, preview, position, null);
                    }
                } else if (preview.rowReferenceValid && newFrame && captureNs > lastCommandNs
                        && captureNs >= lastDriveCommandNs + BASELINE_QUIET_NS) {
                    baseline.add(captureNs, preview.rowBearingDeg);
                }
                double baselineBearing = baseline.stableMean(now);
                if (measuring && newFrame && preview.rowReferenceValid && captureNs > lastCommandNs) {
                    sweep.add(captureNs, preview.rowBearingDeg);
                }

                boolean left = input.dpad_left;
                boolean right = input.dpad_right;
                boolean triangle = input.triangle;
                boolean circle = input.circle;
                int steps = (left && !previousLeft ? 1 : 0) - (right && !previousRight ? 1 : 0);
                if (input.left_bumper && (steps != 0 || trianglePressed)) {
                    double next = clamp(trianglePressed ? 0.5
                            : position + steps * JOG_DEGREES * direction / angleScale, minimum, maximum);
                    if (Math.abs(next - position) >= 0.001) {
                        measuring = quietChassis && preview.rowReferenceValid && Double.isFinite(baselineBearing)
                                && now - lastCommandNs >= BASELINE_QUIET_NS;
                        if (measuring) {
                            sweep.start(now, baselineBearing, position, next);
                            movement = "Recording camera movement; wait for arrival, then press Circle";
                        } else {
                            movement = "Step commanded; measurement needs a fitted row centre and a quiet baseline";
                        }
                        measured = null;
                        dependencies.servoControl.setTurretServosPos(next, true);
                        previousCorrectionDeg = (next - position) * direction * angleScale;
                        position = next;
                        lastCommandNs = System.nanoTime();
                        baseline.reset();
                        autoAimGate.reset();
                        movingAim.reset();
                        turretTracking.reset();
                        turretHeadingHistory.reset();
                        shotObservation = null;
                        autoAimReady = false;
                        movingAimReady = false;
                        writeLog(log, "step", now, captureNs, timestamp, preview, position, null);
                    }
                } else if (autoAiming) {
                    measuring = false;
                    boolean holdStationaryAim = stationaryAiming && (autoAimReady
                            || (batchWasFeeding && confirmedOpening
                            && isBatchBearingUsable(preview, captureNs, now, lastCommandNs)));
                    long commandIntervalNs = stationaryAiming ? AUTO_AIM_SETTLE_NS : TRACKING_COMMAND_INTERVAL_NS;
                    if (!holdStationaryAim && trackingWithinTravel
                            && now - lastCommandNs >= commandIntervalNs) {
                        double next = trackingCommandPosition;
                        if (Math.abs(next - position) * angleScale >= TRACKING_COMMAND_DEADBAND_DEG) {
                            previousCorrectionDeg = (next - position) * direction * angleScale;
                            dependencies.servoControl.setTurretServosPos(next, true);
                            position = next;
                            lastCommandNs = System.nanoTime();
                            baseline.reset();
                            autoAimGate.reset();
                            autoAimReady = false;
                            writeLog(log, "odometry-aim", now, captureNs, timestamp, preview, position, null);
                        }
                    }
                    movement = !trackingAvailable ? "Waiting for Pinpoint and turret camera setup"
                            : !trackingWithinTravel ? "Goal outside turret travel"
                            : !hasCameraGoal ? "Aiming from field map; waiting for Limelight"
                            : !confirmedOpening ? "Odometry tracking; waiting for Limelight confirmation"
                            : movingAimReady || autoAimReady ? "Goal aligned"
                            : "Odometry tracking with Limelight corrections";
                } else if (input.right_bumper && !input.left_bumper) {
                    measuring = false;
                    if (autoAimReady) {
                        movement = "Auto aim stable; turret holding";
                    } else if (!preview.valid) {
                        movement = "Aiming test held: " + preview.status;
                    } else if (newFrame) {
                        double correction = TurretCalibrationAim.correctionDegrees(
                                preview.bearingDeg, previousCorrectionDeg, captureNs, lastCommandNs);
                        if (Double.isFinite(correction)) {
                            double next = clamp(position + correction * direction / angleScale, minimum, maximum);
                            if (correction == 0) {
                                movement = "Aiming test: within 1 degree";
                            } else if (Math.abs(next - position) >= 0.001) {
                                dependencies.servoControl.setTurretServosPos(next, true);
                                previousCorrectionDeg = (next - position) * direction * angleScale;
                                position = next;
                                lastCommandNs = System.nanoTime();
                                baseline.reset();
                                autoAimGate.reset();
                                movingAim.reset();
                                movement = "Aiming test: correcting";
                            } else {
                                movement = "Aiming test: at turret travel limit";
                            }
                            writeLog(log, "aim", now, captureNs, timestamp, preview, position, null);
                        }
                    }
                }

                if (circle && !previousCircle && measuring) {
                    measured = sweep.finish(now);
                    measuring = false;
                    movement = measured.status;
                    writeLog(log, "measurement", now, captureNs, timestamp, preview, position, measured);
                    if (log != null) log.flush();
                }
                previousLeft = left;
                previousRight = right;
                previousTriangle = triangle;
                previousCircle = circle;

                double motorRpm1 = motors.getMotorRPM(MotorConstants.outtake1);
                double motorRpm2 = motors.getMotorRPM(MotorConstants.outtake2);
                double rpmTolerance = 0.02 * selectedRpm;
                boolean manualRpmReady = selectedRpm > 0 && flywheelEnabled
                        && Math.abs(motorRpm1 - selectedRpm) <= rpmTolerance
                        && Math.abs(motorRpm2 - selectedRpm) <= rpmTolerance;
                boolean qualifyPreSpin = preSpinning && (!autoToggle || manualRpmReady);
                boolean autoRpmReady = autoRpmGate.update(System.nanoTime(), autoAiming || qualifyPreSpin,
                        autoWasActive && latchOpen,
                        selectedRpm, motorRpm1, motorRpm2);
                boolean transferBall = BALL_SENSORS_PRESENT && dependencies.sensorControl.isTransferBall();
                boolean intakeBall = BALL_SENSORS_PRESENT && dependencies.sensorControl.isIntakeBall();
                long feedNow = System.nanoTime();
                boolean autoSpinRequested = !shootHeld && !latchToggle && !loadToggle
                        && (autoWasActive != autoToggle);
                boolean holdTrim = shootHeld || (latchOpen && !feed.isAutoRpmRecovering())
                        || (autoSpinRequested && (!canAutoShoot || (autoRpmReady && (autoAimReady || movingAimReady))));
                double compensatedRpm = rpmTrim.update(feedNow, autoSpinRequested || flywheelEnabled,
                        holdTrim, selectedRpm, motorRpm1, motorRpm2);
                boolean trimSettled = rpmTrim.isSettled();
                autoAimReady = autoAimReady && autoAimGate.update(feedNow, trackStationaryShot, confirmedOpening,
                        false, preview.bearingDeg, captureNs, earliestAutoCaptureNs, usableAutoRow, preview.rowBearingDeg);
                boolean aimRowHold = autoAimReady && autoAimGate.isHoldingFromRow();
                TurretCalibrationShotRange.Status stationaryRangeStatus = shotRange.stationaryStatus(
                        feedNow, earliestAutoCaptureNs, aimRowHold, selectedRpm);
                boolean stationaryRangeReady = stationaryAiming
                        && stationaryRangeStatus == TurretCalibrationShotRange.Status.READY;
                boolean stationaryVisionReady = hasCameraGoal && trackingWithinTravel
                        && (confirmedOpening || (!preview.valid && aimRowHold));
                boolean movingBatchAimUsable = false;
                if (movingAimReady || (hasFedWithOpenLatch && movingAiming && shotObservation != null)) {
                    double headingAtFeed = headingAt(chassisPose, feedNow, motionSampleNs, chassisOmega);
                    double yawAtFeed = turretHeadingHistory.estimate(feedNow) - headingAtFeed;
                    TurretCalibrationMovingShot.Solution latest = solveMeasuredShot(shotObservation, feedNow,
                            motionSampleNs, chassisPose, headingAtFeed, yawAtFeed, chassisVx, chassisVy, chassisOmega);
                    boolean movingSolutionUsable = trackingWithinTravel && isMovingRangeValid(shotObservation, latest)
                            && isShotWithinTravel(latest, yawAtFeed, angleScale, direction, minimum, maximum)
                            && selectedRpm == TurretCalibrationShotRange.RPM;
                    movingBatchAimUsable = movingSolutionUsable
                            && Math.abs(latest.residualDeg) <= BATCH_MAX_AIM_ERROR_DEG;
                    if (movingAimReady) {
                        movingAimReady = movingAim.update(feedNow, movingSolutionUsable,
                                false, shotObservation.captureNs, latest != null ? latest.residualDeg : Double.NaN);
                    }
                }
                boolean batchAimUsable = movingBatchAimUsable || (stationaryRangeReady && stationaryVisionReady
                        && (autoAimReady || isBatchBearingUsable(preview, captureNs, feedNow, lastCommandNs)));
                boolean shotAimReady = movingAimReady || (autoAimReady && stationaryRangeReady && stationaryVisionReady);
                boolean batchRpmUsable = TurretCalibrationRpmGate.isUsableDuringBatch(selectedRpm, motorRpm1, motorRpm2);
                double latchSettleSec = OuttakeConstants.latchOpenSettleSec;
                feed.update(feedNow, shootHeld, loadToggle, latchToggle, autoToggle,
                        canAutoShoot, shotAimReady,
                        (autoWasActive || autoToggle) && !shootHeld ? autoRpmReady : manualRpmReady,
                        transferBall, intakeBall, latchSettleSec, batchAimUsable, batchRpmUsable,
                        autoControlsAllowed, latchLockedNs);
                if (autoWasActive || autoToggle) autoShotStatus = feed.getStatus();
                boolean flywheelRunning = flywheelEnabled || feed.isAutoShotActive();
                boolean rpmReady = feed.isAutoShotActive() ? autoRpmReady : manualRpmReady;
                double targetRpm = flywheelRunning ? compensatedRpm : 0;
                motors.setMotorRPM(MotorConstants.outtake,
                        targetRpm * MotorConstants.OUTTAKE_TICKS_PER_REVOLUTION / 60.0);
                if (latchOpen != feed.isLatchOpen()) {
                    setLoadingMotors(motors, false, false);
                    latchOpen = feed.isLatchOpen();
                    dependencies.servoControl.setServoPos(ServoConstants.lockServo, latchOpen
                            ? OuttakeConstants.lockServoUnlockedPos : OuttakeConstants.lockServoLockedPos);
                    if (!latchOpen) latchLockedNs = System.nanoTime();
                }
                boolean transferRunning = feed.isTransferRunning() && (latchOpen
                        || (Double.isFinite(latchSettleSec) && latchSettleSec >= 0
                        && System.nanoTime() - latchLockedNs >= latchSettleSec * 1e9));
                setLoadingMotors(motors, feed.isIntakeRunning(), transferRunning);
                drivebase.gamepadDrive(input, DRIVE_POWER);
                motors.setMotors(MotorConstants.allDrive);

                boolean autoActive = feed.isAutoShotActive();
                if (log != null && (autoActive || autoWasActive || autoToggle)) {
                    int flags = (autoActive ? 1 : 0) | (canAutoShoot ? 2 : 0)
                            | (autoAimReady || movingAimReady ? 4 : 0) | (autoRpmReady ? 8 : 0)
                            | (transferBall ? 16 : 0) | (intakeBall ? 32 : 0)
                            | (latchOpen ? 64 : 0) | (feed.isIntakeRunning() ? 128 : 0)
                            | (transferRunning ? 256 : 0) | (feed.isTransferRunning() ? 512 : 0)
                            | (trimSettled ? 1024 : 0) | (aimRowHold ? 2048 : 0)
                            | (movingRequested ? 4096 : 0) | (movingMotionReady ? 8192 : 0);
                    boolean changed = flags != previousAutoFlags || !autoShotStatus.equals(previousAutoStatus);
                    if (changed || feedNow - lastAutoLogNs >= AUTO_LOG_INTERVAL_NS) {
                        writeCameraFields(log, "auto", feedNow, captureNs, timestamp, preview, position, null);
                        log.printf(Locale.US,
                                ",%b,%b,%b,%b,%b,%b,%b,%b,%b,%b,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,\"%s\",%.1f,%b,%b,%b,%b,%b,%.3f,%.2f,%.3f,%.6f,%.3f,%.1f,%.2f,%s,%.1f",
                                autoActive, canAutoShoot, autoAimReady || movingAimReady, autoRpmReady,
                                transferBall, intakeBall,
                                latchOpen, feed.isIntakeRunning(), feed.isTransferRunning(), transferRunning,
                                selectedRpm, motorRpm1, motorRpm2,
                                chassisVelocity == null ? Double.NaN : chassisVelocity.getX(),
                                chassisVelocity == null ? Double.NaN : chassisVelocity.getY(),
                                chassisVelocity == null ? Double.NaN : chassisVelocity.getHeading(),
                                autoShotStatus.replace("\"", "\"\""), targetRpm, BALL_SENSORS_PRESENT,
                                trimSettled, aimRowHold, movingRequested, movingMotionReady,
                                movingShot == null ? Double.NaN : movingShot.residualDeg,
                                movingShot == null ? Double.NaN : movingShot.equivalentRangeIn * 2.54,
                                Math.toDegrees(Math.IEEEremainder(estimatedTurretYaw, 2 * Math.PI)),
                                movingAiming ? trackingCommandPosition : Double.NaN, preview.rowAxisDeg,
                                motors.getMotorVelocity(MotorConstants.transfer),
                                motors.getMotorCurrent(MotorConstants.transfer),
                                stationaryAiming ? stationaryRangeStatus.name() : "",
                                hasCameraGoal ? (feedNow - fieldGoal.getLastAcceptedCaptureNs()) / 1e6 : Double.NaN);
                        writePinpointFields(log, chassisPose, input);
                        lastAutoLogNs = feedNow;
                        previousAutoFlags = flags;
                        previousAutoStatus = autoShotStatus;
                    }
                }
                if (newFrame) writeLog(log, "frame", now, captureNs, timestamp, preview, position, null);
                if (now - lastLogHeartbeatNs >= 1_000_000_000L) {
                    if (log != null) {
                        writeCameraFields(log, "status", now, captureNs, timestamp, preview, position, null);
                        log.print(EMPTY_AUTO_LOG_FIELDS);
                        writePinpointFields(log, chassisPose, input);
                        log.flush();
                    }
                    lastLogHeartbeatNs = now;
                }
                if (now - lastTelemetryNs >= 100_000_000L) {
                    addControlHelp();
                    if (motionValid) {
                        telemetry.addData("Pinpoint pose", "X %.1f in | Y %.1f in | %.1f deg",
                                chassisPose.getX(), chassisPose.getY(), Math.toDegrees(chassisPose.getHeading()));
                    } else {
                        telemetry.addData("Pinpoint pose", "Waiting for odometry");
                    }
                    telemetry.addData("Auto shot (Cross)", "%s | %s",
                            autoActive ? "ON" : "OFF", autoShotStatus);
                    if (autoActive) {
                        telemetry.addData("Auto readiness", "Chassis %s | Aim %s | RPM %s | Loading %s",
                                stationaryReady ? "still" : movingMotionReady ? "driving" : "waiting",
                                aimRowHold ? "tag row hold" : autoAimReady || movingAimReady ? "ready" : "waiting",
                                autoRpmReady ? "ready" : "waiting",
                                BALL_SENSORS_PRESENT ? (transferBall ? "staged" : "waiting") : "timed");
                        if (movingRequested) {
                            telemetry.addData("Driving shot", "%.1f in/s | %s", chassisSpeed,
                                    !movingMotionReady ? "Waiting for odometry"
                                            : !hasCameraGoal ? "Waiting for Limelight shot confirmation"
                                            : movingShot == null || !movingShot.valid
                                                    ? "Odometry tracking; waiting for shot confirmation"
                                            : selectedRpm != TurretCalibrationShotRange.RPM ? "Select 3170 RPM for moving feed"
                                            : !movingInRange ? "Outside tested shot range"
                                            : !movingWithinTravel ? "Outside turret travel"
                                            : !Double.isFinite(observedWorldHeading) ? "Measuring turret heading"
                                            : movingAimReady ? "Lead aligned" : "Tracking lead");
                        } else if (stationaryAiming) {
                            telemetry.addData("Stationary shot", "%s | %.0f-%.0f cm from pivot",
                                    stationaryRangeStatus.description, TurretCalibrationShotRange.STATIONARY_MIN_CM,
                                    TurretCalibrationShotRange.STATIONARY_MAX_CM);
                        }
                    }
                    telemetry.addData("Camera preview", preview.status);
                    telemetry.addData("Goal reference", !hasCameraGoal ? "BioBuzz field map; waiting for Limelight"
                            : confirmedOpening ? "Odometry + confirmed Limelight"
                            : "Odometry; awaiting matching Limelight frames");
                    telemetry.addData("Selected goal", "Red 34-37; %d tags", preview.tagsUsed);
                    telemetry.addData("Horizontal range from pivot (cm)", "%.1f", preview.horizontalRangeIn * 2.54);
                    telemetry.addData("Opening height (cm)", "%.1f (reported 135; height reference pending)", preview.openingHeightIn * 2.54);
                    telemetry.addData("Opening bearing / pose disagreement", "%.2f deg / %.1f cm",
                            preview.bearingDeg, preview.maxSeparationIn * 2.54);
                    telemetry.addData("Servo / nominal angle", "%.4f / %.1f deg", position,
                            (position - 0.5) * angleScale * direction);
                    telemetry.addData("Movement", movement);
                    telemetry.addData("Baseline", quietChassis && preview.rowReferenceValid
                            && Double.isFinite(baseline.stableMean(now))
                            ? "Camera bearing stable; step can be measured" : "Waiting for stable camera bearing");
                    telemetry.addData("Flywheel", "%.0f selected | %.0f commanded | %.0f / %.0f actual | %s",
                            selectedRpm, targetRpm,
                            motorRpm1, motorRpm2, !flywheelRunning ? "OFF"
                                    : preSpinning && autoRpmReady && manualRpmReady ? "READY FOR CROSS"
                                    : rpmReady ? "READY" : "SPINNING");
                    telemetry.addData("Intake / transfer", "%s / %s",
                            feed.isIntakeRunning() ? "ON" : "OFF", transferRunning ? "ON" : "OFF");
                    telemetry.addData("Loading / manual shot", feed.getStatus());
                    telemetry.addData("Ball latch", latchOpen ? "UNLOCKED" : "LOCKED");
                    telemetry.addData("Row centre reference (3+ tags)", preview.rowReferenceValid
                            ? String.format(Locale.US, "%.2f deg", preview.rowBearingDeg)
                            : "Waiting for three consistent tag centres");
                    if (measured != null && measured.valid) {
                        telemetry.addData("Observed travel / mapping", "%.2f deg / %.1f deg per servo unit",
                                measured.observedTravelDeg, measured.degreesPerServoUnit);
                        telemetry.addData("95%% arrival / effective speed", "%.3f s / %.1f deg/s",
                                measured.timeTo95Sec, measured.effectiveDegreesPerSec);
                        telemetry.addData("Final camera spread (deg)", "%.2f", measured.finalSpreadDeg);
                    }
                    telemetry.addLine("Range is from pivot; 90 cm tape reference is from ball release");
                    telemetry.addLine("Keep chassis/goal still for motion measurements; values are not saved as calibration");
                    telemetry.addData("Log", logStatus);
                    telemetry.update();
                    lastTelemetryNs = now;
                }
                sleep(20);
            }
        } finally {
            try {
                motors.setMotorSpeed(MotorConstants.all, 0);
                motors.setMotors(MotorConstants.all);
            } finally {
                try {
                    dependencies.servoControl.setServoStartPos();
                } finally {
                    if (log != null) log.close();
                }
            }
        }
    }

    private void addControlHelp() {
        telemetry.addLine("Left stick: move/strafe | Right stick: turn");
        telemetry.addLine("Hold RB: aim | LB + D-pad Left/Right: 5-degree step");
        telemetry.addLine("LB + Triangle: neutral | Circle: finish movement measurement");
        telemetry.addLine("Square: intake + transfer on/off | Triangle: lock/unlock latch");
        telemetry.addLine("Cross: auto on/off | Left Trigger: pre-spin flywheel on/off or stop auto");
        telemetry.addLine("D-pad Up/Down: +/-25 RPM | Hold Right Trigger: manual shot");
    }

    private static float applyDeadband(float value) {
        return Math.abs(value) > STICK_DEADBAND ? value : 0;
    }

    private static boolean isBatchBearingUsable(GoalCameraPreview.Result preview,
                                                long captureNs, long nowNs, long lastCommandNs) {
        return preview.valid && captureNs > lastCommandNs && nowNs >= captureNs
                && nowNs - captureNs <= MAX_MOVING_FRAME_AGE_NS
                && Math.abs(preview.bearingDeg) <= BATCH_MAX_AIM_ERROR_DEG;
    }

    private static Pose readChassisVelocity(Dependencies dependencies) {
        dependencies.pedroLocalizer.update();
        return dependencies.pedroLocalizer.getPinpoint().getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                ? dependencies.pedroLocalizer.getVelocity() : null;
    }

    private static TurretCalibrationMovingShot.Solution solveMeasuredShot(ShotObservation observation,
                                                                         long nowNs, long poseNs, Pose pose,
                                                                         double heading, double turretYaw,
                                                                         double vx, double vy, double omega) {
        if (observation == null) return null;
        long frameAgeNs = nowNs - observation.captureNs;
        if (frameAgeNs < 0 || frameAgeNs > MAX_MOVING_FRAME_AGE_NS
                || !observation.mount.sameAs(GoalCameraCalibration.getNumericalMount())) return null;

        return solveShotAtPose(observation.goalX, observation.goalY, observation.mount, nowNs, poseNs, pose,
                heading, turretYaw, vx, vy, omega, MOVING_LOOK_AHEAD_SEC);
    }

    private static double trackingPosition(double goalX, double goalY, GoalCameraCalibration.Mount mount,
                                           long nowNs, long poseNs, Pose pose, boolean stationary,
                                           double vx, double vy, double omega, double angleScale, double direction) {
        if (stationary) {
            vx = 0;
            vy = 0;
            omega = 0;
        }
        double heading = headingAt(pose, nowNs, poseNs, omega);
        // Yaw zero expresses the desired steering angle in the chassis frame.
        TurretCalibrationMovingShot.Solution aim = solveShotAtPose(goalX, goalY, mount,
                nowNs, poseNs, pose, heading, 0, vx, vy, omega, stationary ? 0 : MOVING_LOOK_AHEAD_SEC);
        return aim != null && aim.valid
                ? positionForTrackingYaw(Math.toRadians(aim.correctionDeg), angleScale, direction) : Double.NaN;
    }

    private static TurretCalibrationMovingShot.Solution solveShotAtPose(double goalX, double goalY,
            GoalCameraCalibration.Mount mount, long nowNs, long poseNs, Pose pose,
            double heading, double turretYaw, double vx, double vy, double omega, double lookAheadSec) {
        long poseAgeNs = nowNs - poseNs;
        if (pose == null || mount == null || poseAgeNs < 0 || poseAgeNs > MAX_MOVING_FRAME_AGE_NS) return null;
        double elapsedSec = poseAgeNs / 1e9;
        double forward = mount.pivotForwardIn;
        double left = mount.pivotLeftIn;
        double offsetX = offsetX(forward, left, heading);
        double offsetY = offsetY(forward, left, heading);
        double pivotX = pose.getX() + vx * elapsedSec + offsetX;
        double pivotY = pose.getY() + vy * elapsedSec + offsetY;
        double pivotVx = vx - omega * offsetY;
        double pivotVy = vy + omega * offsetX;
        return TurretCalibrationMovingShot.solveAtPose(goalX, goalY,
                pivotX, pivotY, heading, turretYaw, pivotVx, pivotVy, omega,
                MOVING_FLIGHT_SEC, lookAheadSec);
    }

    private static double headingAt(Pose pose, long nowNs, long poseNs, double omega) {
        return pose == null ? Double.NaN : pose.getHeading() + omega * ((nowNs - poseNs) / 1e9);
    }

    private static boolean isMovingRangeValid(ShotObservation observation,
                                              TurretCalibrationMovingShot.Solution shot) {
        return observation != null && shot != null && shot.valid
                && TurretCalibrationShotRange.allowsMoving(shot.equivalentRangeIn, observation.openingHeightIn);
    }

    private static boolean isShotWithinTravel(TurretCalibrationMovingShot.Solution shot, double turretYaw,
                                              double angleScale, double direction, double minimum, double maximum) {
        if (shot == null || !shot.valid) return false;
        double position = positionForTrackingYaw(turretYaw + Math.toRadians(shot.correctionDeg),
                angleScale, direction);
        return position >= minimum && position <= maximum;
    }

    private static double turretYaw(double position, double angleScale, double direction) {
        return Math.toRadians((position - OuttakeConstants.getTurretStartPos()) * angleScale * direction);
    }

    private static double positionForTrackingYaw(double targetMinusHeadingRad, double angleScale, double direction) {
        // The steering command uses chassis heading minus target heading.
        double headingMinusTargetRad = -targetMinusHeadingRad;
        double commandDegrees = Math.toDegrees(Math.atan2(Math.sin(headingMinusTargetRad),
                Math.cos(headingMinusTargetRad)));
        return OuttakeConstants.getTurretStartPos() + commandDegrees * direction / angleScale;
    }

    private static double offsetX(double forward, double left, double heading) {
        return forward * Math.cos(heading) - left * Math.sin(heading);
    }

    private static double offsetY(double forward, double left, double heading) {
        return forward * Math.sin(heading) + left * Math.cos(heading);
    }

    private static final class ShotObservation {
        final long captureNs;
        final double goalX, goalY, openingHeightIn;
        final GoalCameraCalibration.Mount mount;

        private ShotObservation(long captureNs, double goalX, double goalY, double openingHeightIn,
                                GoalCameraCalibration.Mount mount) {
            this.captureNs = captureNs;
            this.goalX = goalX;
            this.goalY = goalY;
            this.openingHeightIn = openingHeightIn;
            this.mount = mount;
        }

        static ShotObservation from(long captureNs, TurretCalibrationPoseHistory.Sample pose,
                                    double turretYawRad, GoalCameraPreview.Result preview,
                                    GoalCameraCalibration.Mount mount) {
            double pivotX = pose.x + offsetX(mount.pivotForwardIn, mount.pivotLeftIn, pose.headingRad);
            double pivotY = pose.y + offsetY(mount.pivotForwardIn, mount.pivotLeftIn, pose.headingRad);
            double bearing = pose.headingRad + turretYawRad + Math.toRadians(preview.bearingDeg);
            double goalX = pivotX + preview.horizontalRangeIn * Math.cos(bearing);
            double goalY = pivotY + preview.horizontalRangeIn * Math.sin(bearing);
            return new ShotObservation(captureNs, goalX, goalY, preview.openingHeightIn, mount);
        }
    }

    private static void setLoadingMotors(MotorControl motors, boolean intake, boolean transfer) {
        motors.setMotorSpeed(MotorConstants.intake, intake ? 1.0 : 0);
        motors.setMotorSpeed(MotorConstants.transfer, transfer ? 1.0 : 0);
        motors.setMotors(MotorConstants.intake);
        motors.setMotors(MotorConstants.transfer);
    }

    private static void writeLog(PrintWriter log, String event, long now, long captureNs, double timestamp,
                                 GoalCameraPreview.Result preview, double position,
                                 TurretSweepMeasurement.Result measured) {
        if (log == null) return;
        writeCameraFields(log, event, now, captureNs, timestamp, preview, position, measured);
        log.print(EMPTY_AUTO_LOG_FIELDS);
        log.println(",,,,,");
    }

    private static void writePinpointFields(PrintWriter log, Pose pose, Gamepad input) {
        log.printf(Locale.US, ",%.3f,%.3f,%.3f,%.3f,%.3f%n",
                pose == null ? Double.NaN : pose.getX(), pose == null ? Double.NaN : pose.getY(),
                pose == null ? Double.NaN : Math.toDegrees(pose.getHeading()),
                input.left_stick_x, input.right_stick_x);
    }

    private static void writeCameraFields(PrintWriter log, String event, long now, long captureNs, double timestamp,
                                          GoalCameraPreview.Result preview, double position,
                                          TurretSweepMeasurement.Result measured) {
        log.printf(Locale.US, "%s,%d,%d,%.6f,%b,%d,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%b,%.6f,\"%s\"",
                event, now, captureNs, timestamp, preview.valid, preview.tagsUsed,
                preview.horizontalRangeIn * 2.54, preview.openingHeightIn * 2.54,
                preview.bearingDeg, preview.maxSeparationIn * 2.54, position,
                measured == null ? Double.NaN : measured.observedTravelDeg,
                measured == null ? Double.NaN : measured.degreesPerServoUnit,
                measured == null ? Double.NaN : measured.timeTo95Sec,
                measured == null ? Double.NaN : measured.effectiveDegreesPerSec,
                measured == null ? Double.NaN : measured.finalSpreadDeg,
                preview.rowReferenceValid, preview.rowBearingDeg, preview.status.replace("\"", "\"\""));
    }

    private static double servoForAngle(double angle, double scale, double direction) {
        return 0.5 + angle * direction / scale;
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
