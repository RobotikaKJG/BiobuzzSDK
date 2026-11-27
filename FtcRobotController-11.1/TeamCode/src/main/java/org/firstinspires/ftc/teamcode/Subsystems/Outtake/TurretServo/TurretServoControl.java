package org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo;

import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Servo.ServoControl;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeConstants;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootController;

import java.util.function.DoubleSupplier;

public class TurretServoControl {

    private final ServoControl servoControl;
    private final SensorControl sensorControl;
    private final DoubleSupplier angleFeedback;
    private boolean feedbackValid;

    private volatile double targetAngleDeg = OuttakeConstants.turretAimOffsetDeg;  // after limits
    private volatile double turretAngleDeg = OuttakeConstants.turretAimOffsetDeg;  // commanded angle
    private volatile double manualAngleDeg = 0.0;
    private double homeAngleDeg = OuttakeConstants.turretAimOffsetDeg;

    private double lastPos = Double.NaN;           // last servo position commanded
    private long lastNs = 0;
    private AutomaticShootController automaticShoot;
    private double estimatedAngleDeg = OuttakeConstants.turretAimOffsetDeg;
    private long estimateNs;
    private long settledSinceNs;
    private volatile long startupReadyNs;
    private double cameraQuietCommandDeg = Double.NaN;
    private long cameraQuietSinceNs;
    private volatile AimStatus aimStatus;

    public TurretServoControl(ServoControl servoControl, SensorControl sensorControl) {
        this(servoControl, sensorControl, null);
    }

    public TurretServoControl(ServoControl servoControl, SensorControl sensorControl,
                              DoubleSupplier angleFeedback) {
        this.servoControl = servoControl;
        this.sensorControl = sensorControl;
        this.angleFeedback = angleFeedback;
    }

    public void update() {
        boolean automatic = automaticShoot != null && automaticShoot.isAutomaticMode()
                && automaticShoot.isArmed() && AutomaticShootConfig.calibrationConfirmed;
        long now = System.nanoTime();
        advancePhysicalEstimate(now);
        if (OuttakeConstants.turretFixedForward && !automatic) {
            double pos = clamp(OuttakeConstants.getTurretStartPos(),
                    OuttakeConstants.turretServoMin, OuttakeConstants.turretServoMax);
            servoControl.setTurretServosPos(pos);
            turretAngleDeg = (pos - 0.5) * OuttakeConstants.turretServoTravel
                    * OuttakeConstants.turretGearRatio * OuttakeConstants.turretDirection;
            targetAngleDeg = turretAngleDeg;
            lastPos = pos;
            lastNs = System.nanoTime();
            publishAimStatus(now);
            return;
        }
        TurretServoStates mode = OuttakeStates.getTurretServoState();
        boolean home = mode == TurretServoStates.home;
        if (!home && !OuttakeStates.isTurretTrackingEnabled()) {
            publishAimStatus(now);
            return;
        }

        boolean manual = mode == TurretServoStates.manual;
        double angle;
        if (home) {
            angle = homeAngleDeg;
        } else if (manual) {
            angle = manualAngleDeg;
        } else {
            angle = automatic ? automaticShoot.getAimAngleDegrees()
                    : sensorControl.getTurretTargetAngleDegrees();
        }

        // Bad pose data: keep the last good position instead of writing NaN.
        if (Double.isNaN(angle) || Double.isInfinite(angle)) {
            publishAimStatus(now);
            return;
        }

        if (!manual && !home) {
            double adjustedRadians = Math.toRadians(angle + OuttakeConstants.turretAimOffsetDeg);
            angle = Math.toDegrees(Math.atan2(Math.sin(adjustedRadians), Math.cos(adjustedRadians)));

            // A goal behind the robot is outside the turret's travel. Keep the
            // selected stop while it remains unreachable so wrapping at +/-180
            // cannot repeatedly command full sweeps between the two stops.
            boolean goalOutsideTravel = angle < OuttakeConstants.turretLimitRight
                    || angle > OuttakeConstants.turretLimitLeft;
            boolean previousTargetAtLimit = targetAngleDeg == OuttakeConstants.turretLimitRight
                    || targetAngleDeg == OuttakeConstants.turretLimitLeft;
            if (goalOutsideTravel && previousTargetAtLimit) {
                angle = targetAngleDeg;
            }
        }

        // 1) Don't turn past the limits.
        angle = clamp(angle, OuttakeConstants.turretLimitRight, OuttakeConstants.turretLimitLeft);
        targetAngleDeg = angle;

        // 2) Angle -> servo position (0.5 = centered).
        // The turret turns turretGearRatio x as far as the servo, so servo degrees = turret degrees / ratio.
        double pos = 0.5 + (angle * OuttakeConstants.turretDirection)
                / (OuttakeConstants.turretGearRatio * OuttakeConstants.turretServoTravel);
        pos = clamp(pos, OuttakeConstants.turretServoMin, OuttakeConstants.turretServoMax);

        // Tracking commands the current target immediately. Keep manual/home moves
        // ramped, and synchronize their starting point with the latest tracking command.
        pos = slew(pos, !manual && !home);

        // 4) Both servos get the same position (per-servo multipliers are applied in ServoControl).
        servoControl.setTurretServosPos(pos, automatic);

        turretAngleDeg = (pos - 0.5) * OuttakeConstants.turretServoTravel
                * OuttakeConstants.turretGearRatio * OuttakeConstants.turretDirection;
        publishAimStatus(now);
    }

    public void setAutomaticShootController(AutomaticShootController controller) {
        automaticShoot = controller;
    }

    public boolean hasAngleFeedback() { return angleFeedback != null; }

    private void advancePhysicalEstimate(long now) {
        if (angleFeedback != null) {
            double physicalAngle = angleFeedback.getAsDouble();
            feedbackValid = Double.isFinite(physicalAngle);
            estimatedAngleDeg = feedbackValid
                    ? physicalAngle + OuttakeConstants.turretAimOffsetDeg : Double.NaN;
            startupReadyNs = feedbackValid ? now : 0;
            estimateNs = now;
            return;
        }
        double rate = AutomaticShootConfig.turretDegreesPerSec;
        if (startupReadyNs == 0 && Double.isFinite(rate) && rate > 0
                && Double.isFinite(AutomaticShootConfig.turretSettleSec)) {
            // Initial physical position is unknown: allow a full sweep before trusting the estimate.
            startupReadyNs = now + (long) (1e9 * ((OuttakeConstants.turretLimitLeft
                    - OuttakeConstants.turretLimitRight) / rate + AutomaticShootConfig.turretSettleSec));
        }
        if (estimateNs != 0 && Double.isFinite(rate) && rate > 0) {
            double step = rate * Math.min((now - estimateNs) / 1e9, 0.1);
            estimatedAngleDeg += clamp(turretAngleDeg - estimatedAngleDeg, -step, step);
        }
        estimateNs = now;
    }

    private void publishAimStatus(long now) {
        if (!Double.isFinite(estimatedAngleDeg)
                || (angleFeedback == null && (!Double.isFinite(AutomaticShootConfig.turretDegreesPerSec)
                || AutomaticShootConfig.turretDegreesPerSec <= 0))
                || Math.abs(estimatedAngleDeg - turretAngleDeg) > AutomaticShootConfig.aimToleranceDeg) {
            settledSinceNs = 0;
        } else if (settledSinceNs == 0) {
            settledSinceNs = now;
        }
        aimStatus = new AimStatus(now, estimatedAngleDeg, turretAngleDeg, settledSinceNs);
        if (!Double.isFinite(cameraQuietCommandDeg)
                || Math.abs(turretAngleDeg - cameraQuietCommandDeg) > AutomaticShootConfig.aimToleranceDeg * 0.5) {
            cameraQuietCommandDeg = turretAngleDeg;
            cameraQuietSinceNs = now;
        }
        // A slow conservative travel model cannot reconstruct camera orientation during a sweep.
        // Publish invalid samples until both estimated arrival and a quiet command window agree.
        boolean cameraAngleKnown = angleFeedback != null ? feedbackValid
                : startupReadyNs > 0 && now >= startupReadyNs
                && settledSinceNs > 0
                && (now - settledSinceNs) / 1e9 >= AutomaticShootConfig.turretSettleSec
                && (now - cameraQuietSinceNs) / 1e9 >= AutomaticShootConfig.turretSettleSec;
        sensorControl.recordTurretAngle(now, cameraAngleKnown
                ? Math.toRadians(estimatedAngleDeg - OuttakeConstants.turretAimOffsetDeg) : Double.NaN);
    }

    /** Uses measured angle when connected, otherwise a calibrated estimate; rejects clamped goals. */
    public boolean isSettledForAutomaticShot(double geometricAngleDeg, long now) {
        double required = Math.toDegrees(Math.atan2(
                Math.sin(Math.toRadians(geometricAngleDeg + OuttakeConstants.turretAimOffsetDeg)),
                Math.cos(Math.toRadians(geometricAngleDeg + OuttakeConstants.turretAimOffsetDeg))));
        AimStatus current = aimStatus;
        return Double.isFinite(required) && required >= OuttakeConstants.turretLimitRight
                && required <= OuttakeConstants.turretLimitLeft && current != null
                && startupReadyNs > 0 && now >= startupReadyNs
                && now >= current.timestampNs
                && (now - current.timestampNs) / 1e9 <= AutomaticShootConfig.maxPoseAgeSec
                && current.settledSinceNs > 0
                && (now - current.settledSinceNs) / 1e9 >= AutomaticShootConfig.turretSettleSec
                && Math.abs(current.estimatedAngleDeg - required) <= AutomaticShootConfig.aimToleranceDeg
                && Math.abs(current.commandedAngleDeg - required) <= AutomaticShootConfig.aimToleranceDeg;
    }

    private static final class AimStatus {
        final long timestampNs;
        final double estimatedAngleDeg;
        final double commandedAngleDeg;
        final long settledSinceNs;
        AimStatus(long timestampNs, double estimatedAngleDeg, double commandedAngleDeg, long settledSinceNs) {
            this.timestampNs = timestampNs;
            this.estimatedAngleDeg = estimatedAngleDeg;
            this.commandedAngleDeg = commandedAngleDeg;
            this.settledSinceNs = settledSinceNs;
        }
    }

    private double slew(double desired, boolean immediate) {
        long now = System.nanoTime();
        if (immediate || Double.isNaN(lastPos)) {
            lastPos = desired;
        } else {
            double dt = clamp((now - lastNs) / 1e9, 0.0, 0.05);
            double maxStep = OuttakeConstants.turretServoSlewPerSec * dt;
            lastPos += clamp(desired - lastPos, -maxStep, maxStep);
        }
        lastNs = now;
        return lastPos;
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    public double getTurretAngleDeg() { return turretAngleDeg; }

    public double getTargetAngleDeg() { return targetAngleDeg; }

    public void setManualAngleDeg(double angle) { this.manualAngleDeg = angle; }

    public void setHomeAngleDeg(double angle) { this.homeAngleDeg = angle; }
}
