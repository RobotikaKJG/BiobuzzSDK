package org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot;

import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.AutoIntakeTransfer.AutoIntakeTransferStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeMotor.IntakeMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.LockServo.LockServoStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.TransferMotor.TransferMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoCycleShoot.AutoCycleShootStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretServoControl;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretServoStates;

/** Control-loop owner of automatic aiming, flywheel commands and permission to feed. */
public final class AutomaticShootController {
    private final SensorControl sensors;
    private final MotorControl motors;
    private final TurretServoControl turret;
    private volatile boolean automaticMode;
    private volatile boolean armed;
    private volatile boolean feedReady;
    private volatile AimCommand aim;
    private volatile String status = "Manual mode";
    private String pauseReason = "Paused; Share resumes";
    private long readySinceNs;
    private long burstStartedNs;
    private long accelerationSampleNs;
    private double previousVx;
    private double previousVy;
    private double acceleration;

    public AutomaticShootController(SensorControl sensors, MotorControl motors, TurretServoControl turret) {
        this.sensors = sensors;
        this.motors = motors;
        this.turret = turret;
    }

    public void reset(boolean automaticMode) {
        this.automaticMode = automaticMode;
        armed = automaticMode;
        feedReady = false;
        aim = null;
        readySinceNs = 0;
        burstStartedNs = 0;
        accelerationSampleNs = 0;
        sensors.configureCameraForAutomaticShooting(automaticMode);
        sensors.setGoalClusterOverride(automaticMode && GlobalVariables.alliance == Alliance.Red ? 34 : 0);
        sensors.setMinimumGoalCalibrationTags(automaticMode ? 1 : 2);
        status = automaticMode ? "Waiting for calibration and goal" : "Manual mode";
    }

    public boolean isAutomaticMode() { return automaticMode; }
    public boolean isArmed() { return automaticMode && armed; }
    public String getStatus() { return status; }
    public AimCommand getAimCommand() { return aim; }

    /** Share resumes after a manual stop; a stop never automatically re-arms itself. */
    public void setArmed(boolean armed) {
        this.armed = automaticMode && armed;
        feedReady = false;
        readySinceNs = 0;
        pauseReason = "Paused; Share resumes";
        if (this.armed) IntakeStates.setManualStop(false);
    }

    public void reportFeedTimeout() {
        pauseReason = "Feed timeout; clear queue and press Share";
        stop(pauseReason, true);
    }

    public double getCommandedRpm() {
        AimCommand current = aim;
        return isArmed() && current != null ? current.solution.rpm : 0.0;
    }

    public double getAimAngleDegrees() {
        AimCommand current = aim;
        return isArmed() && current != null ? current.solution.angleDeg : Double.NaN;
    }

    public void update() {
        if (!automaticMode) return;
        long now = System.nanoTime();
        if (!armed || IntakeStates.isManualStop()) {
            stop(pauseReason, true);
            return;
        }
        String invalidConfig = readinessConfigError();
        if (invalidConfig != null) {
            stop(invalidConfig, false);
            return;
        }
        SensorControl.ShotObservation input = sensors.getShotObservation();
        if (!fresh(input.timestampNs, now, AutomaticShootConfig.maxPoseAgeSec)
                || !fresh(input.velocityTimestampNs, now, AutomaticShootConfig.maxPoseAgeSec)) {
            stop("Waiting for fresh odometry and velocity", false);
            return;
        }
        updateAcceleration(input);
        if (AutomaticShootConfig.motionAllowed
                && (!positive(AutomaticShootConfig.maxAccelerationInchesPerSec2)
                || acceleration > AutomaticShootConfig.maxAccelerationInchesPerSec2)) {
            stop("Acceleration exceeds calibrated limit", false);
            return;
        }
        if (!fresh(input.goalCaptureNs, now, AutomaticShootConfig.maxVisionAgeSec)) {
            stop("Waiting for a fresh alliance goal observation", false);
            return;
        }
        double poseAge = (now - input.timestampNs) / 1e9;
        ShotSolver.Solution solution = ShotSolver.solve(
                input.xIn + input.vxInPerSec * poseAge,
                input.yIn + input.vyInPerSec * poseAge,
                input.headingRad + input.omegaRadPerSec * poseAge,
                input.vxInPerSec, input.vyInPerSec, input.omegaRadPerSec,
                input.goalXIn, input.goalYIn, input.goalHeightIn);
        if (!solution.valid) {
            stop(solution.reason, false);
            return;
        }
        aim = new AimCommand(now, input.goalCaptureNs, solution);
        if (!OuttakeStates.isTurretTrackingEnabled()
                || OuttakeStates.getTurretServoState() != TurretServoStates.tracking) {
            hold("Turret tracking paused or manual");
        } else if (!turret.isSettledForAutomaticShot(solution.angleDeg, now)) {
            hold("Waiting for turret travel / settling");
        } else if (!shooterMotorsReady(solution.rpm)) {
            hold("Waiting for both shooter motors at target RPM");
        } else {
            if (readySinceNs == 0) readySinceNs = now;
            feedReady = (now - readySinceNs) / 1e9 >= AutomaticShootConfig.readyHoldSec;
            status = feedReady ? "Ready; shoots automatically when loaded" : "Confirming stable aim and RPM";
        }

        AutoCycleShootStates cycle = OuttakeStates.getAutoCycleShootState();
        if (cycle == AutoCycleShootStates.idle) {
            burstStartedNs = 0;
            if (feedReady && (sensors.isTransferBall() || sensors.isIntakeBall())) {
                OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.recalibrate);
                burstStartedNs = now;
            }
        } else if (burstStartedNs != 0 && (now - burstStartedNs) / 1e9 > 6.0) {
            reportFeedTimeout();
        }
    }

    /** Called at the feed decision AND immediately before intake actuator writes. */
    public boolean isFeedPermitted() {
        long now = System.nanoTime();
        AimCommand current = aim;
        SensorControl.ShotObservation input = sensors.getShotObservation();
        return isArmed() && feedReady && current != null
                && AutomaticShootConfig.calibrationConfirmed
                && !IntakeStates.isManualStop()
                && fresh(current.timestampNs, now, AutomaticShootConfig.maxPoseAgeSec)
                && fresh(input.timestampNs, now, AutomaticShootConfig.maxPoseAgeSec)
                && fresh(input.velocityTimestampNs, now, AutomaticShootConfig.maxPoseAgeSec)
                && fresh(input.goalCaptureNs, now, AutomaticShootConfig.maxVisionAgeSec)
                && fresh(current.goalCaptureNs, now, AutomaticShootConfig.maxVisionAgeSec)
                && OuttakeStates.isTurretTrackingEnabled()
                && OuttakeStates.getTurretServoState() == TurretServoStates.tracking
                && shooterMotorsReady(current.solution.rpm)
                && turret.isSettledForAutomaticShot(current.solution.angleDeg, now);
    }

    public void enforceFeedInterlock() {
        if (!automaticMode) return;
        AutoCycleShootStates cycle = OuttakeStates.getAutoCycleShootState();
        if (!isArmed() || (cycle != AutoCycleShootStates.idle
                && (cycle != AutoCycleShootStates.turnTransfer || !isFeedPermitted()))) {
            IntakeStates.setAutoIntakeTransferState(AutoIntakeTransferStates.idle);
            IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
            IntakeStates.setTransferMotorState(TransferMotorStates.idle);
            IntakeStates.setLockServoState(LockServoStates.lock);
        } else if (cycle != AutoCycleShootStates.turnTransfer) {
            IntakeStates.setLockServoState(LockServoStates.lock);
        }
    }

    private void stop(String reason, boolean disarm) {
        if (disarm) armed = false;
        aim = null;
        feedReady = false;
        readySinceNs = 0;
        burstStartedNs = 0;
        status = reason;
        if (OuttakeStates.getAutoCycleShootState() != AutoCycleShootStates.idle) {
            OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.deactivate);
        }
    }

    private void hold(String reason) {
        feedReady = false;
        readySinceNs = 0;
        status = reason;
    }

    private boolean shooterMotorsReady(double rpm) {
        double ticks = rpm * MotorConstants.OUTTAKE_TICKS_PER_REVOLUTION / 60.0;
        double tolerance = ticks * AutomaticShootConfig.rpmToleranceFraction;
        return Math.abs(motors.getMotorVelocity(MotorConstants.outtake1) - ticks) <= tolerance
                && Math.abs(motors.getMotorVelocity(MotorConstants.outtake2) - ticks) <= tolerance;
    }

    private void updateAcceleration(SensorControl.ShotObservation input) {
        if (input.velocityTimestampNs <= accelerationSampleNs) return;
        double dt = (input.velocityTimestampNs - accelerationSampleNs) / 1e9;
        if (accelerationSampleNs == 0 || dt > 0.25) {
            acceleration = 0;
        } else if (dt < 0.05) {
            return;
        } else {
            acceleration = Math.hypot(input.vxInPerSec - previousVx,
                    input.vyInPerSec - previousVy) / dt;
        }
        previousVx = input.vxInPerSec;
        previousVy = input.vyInPerSec;
        accelerationSampleNs = input.velocityTimestampNs;
    }

    private String readinessConfigError() {
        if (!AutomaticShootConfig.calibrationConfirmed) return "Calibration required; see docs/automatic-shooting.md";
        if ((!turret.hasAngleFeedback() && !positive(AutomaticShootConfig.turretDegreesPerSec))
                || !nonnegative(AutomaticShootConfig.turretSettleSec)
                || !positive(AutomaticShootConfig.aimToleranceDeg)
                || !positive(AutomaticShootConfig.maxPoseAgeSec)
                || !positive(AutomaticShootConfig.maxVisionAgeSec)
                || !positive(AutomaticShootConfig.rpmToleranceFraction)
                || AutomaticShootConfig.rpmToleranceFraction >= 1
                || !nonnegative(AutomaticShootConfig.readyHoldSec)) return "Invalid turret/readiness calibration";
        return null;
    }

    private static boolean positive(double v) { return Double.isFinite(v) && v > 0; }
    private static boolean nonnegative(double v) { return Double.isFinite(v) && v >= 0; }
    private static boolean fresh(long timestamp, long now, double maxAgeSec) {
        return timestamp > 0 && now >= timestamp && (now - timestamp) / 1e9 <= maxAgeSec;
    }

    public static final class AimCommand {
        public final long timestampNs;
        public final long goalCaptureNs;
        public final ShotSolver.Solution solution;
        AimCommand(long timestampNs, long goalCaptureNs, ShotSolver.Solution solution) {
            this.timestampNs = timestampNs;
            this.goalCaptureNs = goalCaptureNs;
            this.solution = solution;
        }
    }
}
