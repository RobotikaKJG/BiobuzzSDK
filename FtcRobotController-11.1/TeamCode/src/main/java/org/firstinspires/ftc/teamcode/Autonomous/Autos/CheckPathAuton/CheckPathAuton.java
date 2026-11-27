package org.firstinspires.ftc.teamcode.Autonomous.Autos.CheckPathAuton;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.AutoCheckPathBlue;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.AutoCheckPathRed;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.Dependencies;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.AutoIntakeTransfer.AutoIntakeTransferStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeMotor.IntakeMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.LockServo.LockServoStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.TransferMotor.TransferMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoCycleShoot.AutoCycleShootStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoOuttakeFarClose.AutoOuttakeFarCloseStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeConstants;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeMotor.OuttakeMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretServoStates;

/** Shared lifecycle for the selectable and standalone Check Path autonomous routines. */
public final class CheckPathAuton {
    private enum Phase { WAIT, SHOOT_PRELOAD, MOVE_X, DONE }

    private final Dependencies dependencies;
    private final IntakeControl intakeControl;
    private final OuttakeControl outtakeControl;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private boolean blue;
    private boolean prepared;
    private boolean started;
    private boolean stopped;
    private double initialWaitSeconds;
    private double shootSeconds;
    private Phase phase = Phase.DONE;

    public CheckPathAuton(Dependencies dependencies, IntakeControl intakeControl,
                          OuttakeControl outtakeControl) {
        this.dependencies = dependencies;
        this.intakeControl = intakeControl;
        this.outtakeControl = outtakeControl;
    }

    public void prepare() {
        if (prepared || stopped) return;
        blue = GlobalVariables.alliance == Alliance.Blue;
        GlobalVariables.isAutonomous = true;
        GlobalVariables.wasAutonomous = false;
        GlobalVariables.far = true;
        GlobalVariables.subCycles = false;
        IntakeStates.setInitialStates();
        OuttakeStates.setInitialStates();
        OuttakeStates.setTurretServoState(TurretServoStates.home);

        Pose start = blue ? AutoCheckPathBlue.getStartPose() : AutoCheckPathRed.getStartPose();
        initialWaitSeconds = blue ? AutoCheckPathBlue.INITIAL_WAIT_SECONDS : 0.0;
        shootSeconds = blue
                ? AutoCheckPathBlue.PRELOAD_SHOOT_SECONDS + AutoCheckPathBlue.LATCH_CLOSE_DELAY_SECONDS
                : AutoCheckPathRed.PRELOAD_SHOOT_SECONDS + AutoCheckPathRed.LATCH_CLOSE_DELAY_SECONDS;
        dependencies.follower.setStartingPose(start);
        dependencies.follower.breakFollowing();
        stopDriveMotors();
        dependencies.sensorControl.initLimelight(SensorControl.GOAL_CALIBRATION_PIPELINE);
        IntakeStates.setLockServoState(LockServoStates.unlock);
        dependencies.turretServoControl.setHomeAngleDeg(OuttakeConstants.turretAimOffsetDeg);
        updateSubsystems();
        prepared = true;

        dependencies.telemetry.addLine(String.format(
                "Place robot at X=%.1f, Y=%.1f inches, heading=%.0f degrees.",
                start.getX(), start.getY(), Math.toDegrees(start.getHeading())));
        dependencies.telemetry.addLine(blue
                ? String.format("Sequence: wait %.1f seconds, shoot for %.1f seconds, then stop in place.",
                        initialWaitSeconds, shootSeconds)
                : String.format("Sequence: shoot for %.1f seconds, then stop in place.", shootSeconds));
    }

    public void start() {
        if (!prepared || started || stopped) return;
        started = true;
        stopDriveMotors();
        IntakeStates.setLockServoState(LockServoStates.unlock);
        if (blue) {
            phase = Phase.WAIT;
            OuttakeStates.setMotorState(OuttakeMotorStates.idle);
            OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.idle);
        } else {
            phase = Phase.SHOOT_PRELOAD;
            startShooting();
        }
        updateSubsystems();
        phaseTimer.reset();
    }

    public void run() {
        if (!started || stopped) return;
        if (phase == Phase.MOVE_X) dependencies.follower.update();
        else stopDriveMotors();
        dependencies.sensorControl.updateLocalizer();

        switch (phase) {
            case WAIT:
                if (phaseTimer.seconds() >= initialWaitSeconds) {
                    startShooting();
                    phase = Phase.SHOOT_PRELOAD;
                    phaseTimer.reset();
                }
                break;
            case SHOOT_PRELOAD:
                if (phaseTimer.seconds() >= shootSeconds) {
                    if (blue) {
                        stopMechanisms();
                        // dependencies.follower.followPath(AutoCheckPathBlue.moveAlongX(), true);
                        // phase = Phase.MOVE_X;
                        phase = Phase.DONE;
                    } else {
                        phase = Phase.DONE;
                    }
                }
                break;
            case MOVE_X:
                if (!dependencies.follower.isBusy()) phase = Phase.DONE;
                break;
            case DONE:
                break;
        }

        if (phase == Phase.DONE) stop();
        else updateSubsystems();
        dependencies.telemetry.addData("Phase", phase);
        if (phase == Phase.WAIT) {
            dependencies.telemetry.addData("Wait remaining (s)", "%.1f",
                    initialWaitSeconds - phaseTimer.seconds());
        }
    }

    public boolean isFinished() {
        return stopped || (started && phase == Phase.DONE);
    }

    public void stop() {
        if (stopped) return;
        phase = Phase.DONE;
        stopMechanisms();
        try {
            dependencies.follower.breakFollowing();
        } finally {
            try {
                updateSubsystems();
            } finally {
                dependencies.motorControl.setMotorSpeed(MotorConstants.all, 0);
                dependencies.motorControl.setMotors(MotorConstants.all);
                if (started) {
                    Pose pose = dependencies.sensorControl.getLocalizerPose();
                    GlobalVariables.lastPose = new Pose(pose.getX(), pose.getY(), pose.getHeading());
                    GlobalVariables.wasAutonomous = true;
                }
                stopped = true;
            }
        }
    }

    private void startShooting() {
        OuttakeStates.setMotorState(OuttakeMotorStates.autonomous);
        OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.activate);
    }

    private void stopDriveMotors() {
        dependencies.motorControl.setMotorSpeed(MotorConstants.allDrive, 0);
        dependencies.motorControl.setMotors(MotorConstants.allDrive);
    }

    private void stopMechanisms() {
        OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.idle);
        OuttakeStates.setMotorState(OuttakeMotorStates.idle);
        OuttakeStates.setAutoOuttakeFarCloseState(AutoOuttakeFarCloseStates.idle);
        IntakeStates.setAutoIntakeTransferState(AutoIntakeTransferStates.stop);
        IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
        IntakeStates.setTransferMotorState(TransferMotorStates.idle);
        IntakeStates.setLockServoState(LockServoStates.lock);
    }

    private void updateSubsystems() {
        outtakeControl.update();
        // Keep both autos open throughout startup, waiting, and the preload shot.
        if (phase == Phase.WAIT || phase == Phase.SHOOT_PRELOAD) {
            IntakeStates.setLockServoState(LockServoStates.unlock);
        }
        intakeControl.update();
        dependencies.turretServoControl.update();
        dependencies.motorControl.setMotors(MotorConstants.notDrive);
    }
}
