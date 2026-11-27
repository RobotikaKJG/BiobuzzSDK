package org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoCycleShoot;

import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.AutoIntakeTransfer.AutoIntakeTransferStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeMotor.IntakeMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.LockServo.LockServoStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.TransferMotor.TransferMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeConstants;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootController;

public class AutoCycleShootControl {
    private final MotorControl motorControl;
    private final AutomaticShootController automaticShoot;
    private AutoCycleShootStates prevAutoCycleShootState = AutoCycleShootStates.idle;

    private static final double FAR_MIN_OUTTAKE_VELOCITY = 1900.0;

    /** Measured speed when armed, capped at the active velocity target. */
    private double armedVelocityTicks = Double.NaN;

    /** Target used to arm the gate, so a speed change cannot retain an old baseline. */
    private double armedTargetTicks = Double.NaN;

    /** Holds feeding after each speed drop until the wheel crosses the resume threshold. */
    private boolean waitingForRecovery = false;

    /** True while turnTransfer is holding the queue for flywheel recovery. */
    private static volatile boolean holdingForRecovery = false;

    /** When the latch unlock was first commanded this shot; NaN until then. */
    private double unlockCommandedSec = Double.NaN;

    public AutoCycleShootControl(MotorControl motorControl) {
        this(motorControl, null);
    }

    public AutoCycleShootControl(MotorControl motorControl, AutomaticShootController automaticShoot) {
        this.motorControl = motorControl;
        this.automaticShoot = automaticShoot;
    }

    /** Used by {@link AutoCycleShootLogic} so pause time doesn't end the shot. */
    public static boolean isHoldingForRecovery() {
        return holdingForRecovery;
    }

    public void update() {
        if (OuttakeStates.getAutoCycleShootState() != prevAutoCycleShootState) {
            if (OuttakeStates.getAutoCycleShootState() != AutoCycleShootStates.turnTransfer) {
                resetFeedGate();
            }
            updateStates();
            prevAutoCycleShootState = OuttakeStates.getAutoCycleShootState();
        } else if (OuttakeStates.getAutoCycleShootState() == AutoCycleShootStates.turnTransfer) {
            updateStates();
        }
    }

    public void updateStates() {
        switch (OuttakeStates.getAutoCycleShootState()) {
            case recalibrate:
                break;
            case activate:
                // Unlock only once turnTransfer is ready to feed — avoids open latch + idle transfer.
                IntakeStates.setAutoIntakeTransferState(AutoIntakeTransferStates.idle);
                break;
            case turnBack:
//                IntakeStates.setTransferMotorState(TransferMotorStates.backward);
                break;
            case turnTransfer:
                if (canFeedBall()) {
                    IntakeStates.setLockServoState(LockServoStates.unlock);
                    if (Double.isNaN(unlockCommandedSec)) {
                        unlockCommandedSec = nowSec();
                    }
                    // The unlock above is only a command; the latch still has to travel.
                    // Hold the feed until it has, or the transfer jams balls into it.
                    // Reuse the recovery pause so this wait does not count against
                    // shootFeedMaxSec — otherwise a long settle aborts ball 2/3.
                    if (nowSec() - unlockCommandedSec < OuttakeConstants.latchOpenSettleSec) {
                        holdingForRecovery = true;
                        IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
                        IntakeStates.setTransferMotorState(TransferMotorStates.idle);
                        break;
                    }
                    holdingForRecovery = false;
                    IntakeStates.setIntakeMotorState(IntakeMotorStates.forward);
                    IntakeStates.setTransferMotorState(TransferMotorStates.forward);
                } else {
                    if (automaticShoot != null && automaticShoot.isAutomaticMode()) {
                        IntakeStates.setLockServoState(LockServoStates.lock);
                        unlockCommandedSec = Double.NaN;
                    }
                    // Wait for spin-up or recovery after a flywheel speed drop.
                    holdingForRecovery = true;
                    IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
                    IntakeStates.setTransferMotorState(TransferMotorStates.idle);
                }
                break;
            case stop:
                holdingForRecovery = false;
                break;
            case turnTransferBack:
                holdingForRecovery = false;
//                IntakeStates.setTransferMotorState(TransferMotorStates.backward);
                break;
            case deactivate:
                resetFeedGate();
                IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
                IntakeStates.setTransferMotorState(TransferMotorStates.idle);
                IntakeStates.setLockServoState(LockServoStates.lock);
                IntakeStates.setAutoIntakeTransferState(AutoIntakeTransferStates.idle);
                break;
            case idle:
                resetFeedGate();
                break;
        }
    }

    private void resetFeedGate() {
        armedVelocityTicks = Double.NaN;
        armedTargetTicks = Double.NaN;
        waitingForRecovery = false;
        holdingForRecovery = false;
        unlockCommandedSec = Double.NaN;
    }

    private static double nowSec() {
        return System.currentTimeMillis() / 1000.0;
    }

    /** Arms at the configured target fraction and waits for recovery after every speed drop. */
    private boolean canFeedBall() {
        if (automaticShoot != null && automaticShoot.isAutomaticMode()) {
            return automaticShoot.isFeedPermitted();
        }
        double v1 = motorControl.getMotorVelocity(MotorConstants.outtake1);
        double v2 = motorControl.getMotorVelocity(MotorConstants.outtake2);
        if (!Double.isFinite(v1) || !Double.isFinite(v2)) return false;

        if (GlobalVariables.isAutonomous && GlobalVariables.far) {
            double target = motorControl.getLastCommandedVelocity(MotorConstants.outtake1);
            if (!Double.isFinite(target) || target <= 0) return false;
            // Lower autonomous targets must not wait for a fixed speed above their target.
            double minimumVelocity = target < FAR_MIN_OUTTAKE_VELOCITY
                    ? target * OuttakeConstants.feedArmSettleFrac : FAR_MIN_OUTTAKE_VELOCITY;
            return (v1 + v2) / 2.0 > minimumVelocity;
        }

        double target = motorControl.getLastCommandedVelocity(MotorConstants.outtake1);
        if (Double.isNaN(target)) {
            // Power control has no velocity command; retain its configured speed fallback.
            target = GlobalVariables.outtakeTargetSpeed;
        }
        if (!Double.isFinite(target) || target <= 0) {
            armedVelocityTicks = Double.NaN;
            armedTargetTicks = Double.NaN;
            waitingForRecovery = false;
            return false;
        }
        if (target != armedTargetTicks) {
            armedVelocityTicks = Double.NaN;
            waitingForRecovery = false;
            armedTargetTicks = target;
        }

        double velocity = Math.min(v1, v2);
        updateFeedGate(velocity, target);
        return !Double.isNaN(armedVelocityTicks) && !waitingForRecovery;
    }

    private void updateFeedGate(double velocity, double target) {
        maybeArm(velocity, target);
        if (Double.isNaN(armedVelocityTicks)) return;

        if (waitingForRecovery) {
            if (velocity >= armedVelocityTicks - OuttakeConstants.feedResumeMarginTicks) {
                waitingForRecovery = false;
            }
        } else if (velocity <= armedVelocityTicks - OuttakeConstants.feedFirstDropTicks) {
            waitingForRecovery = true;
        }
    }

    private void maybeArm(double velocity, double target) {
        if (!Double.isNaN(armedVelocityTicks)) return;

        // Keep the existing arming fractions and exclude overshoot from the recovery baseline.
        if (velocity >= target * OuttakeConstants.feedArmTargetFrac
                || velocity >= target * OuttakeConstants.feedArmSettleFrac) {
            armedVelocityTicks = Math.min(velocity, target);
        }
    }
}
