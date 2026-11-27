package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.Autonomous.Autos.AudienceAuton.AudienceAuton;
import org.firstinspires.ftc.teamcode.Autonomous.Autos.CheckPathAuton.CheckPathAuton;
import org.firstinspires.ftc.teamcode.Autonomous.Autos.GoalAuton.GoalAuton;
import org.firstinspires.ftc.teamcode.Autonomous.Autos.GoalAutonSolo.GoalAutonSolo;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.Subsystems.Control.ButtonStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.AutoIntakeTransfer.AutoIntakeTransferStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeMotor.IntakeMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.LockServo.LockServoStates;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.TransferMotor.TransferMotorStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoCycleShoot.AutoCycleShootStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoOuttakeFarClose.AutoOuttakeFarCloseStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeMotor.OuttakeMotorStates;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretServoControl;


/**
 * This class runs the loop of the autonomous period
 */
public class AutonomousControl {
    private final Follower follower;
    private final TurretServoControl turretServoControl;
    private final MotorControl motorControl;
    private final GoalAuton goalAuton;
    private final GoalAutonSolo goalAutonSolo;
    private final AudienceAuton audienceAuton;
    private final IntakeControl intakeControl;
    private final OuttakeControl outtakeControl;
    private final SensorControl sensorControl;
    private final CheckPathAuton checkPathAuton;
    private boolean started;
    private boolean stopped;


    public AutonomousControl(Follower follower, MotorControl motorControl, GoalAuton goalAuton,
                             GoalAutonSolo goalAutonSolo, AudienceAuton audienceAuton,
                             IntakeControl intakeControl, OuttakeControl outtakeControl,
                             TurretServoControl turretServoControl, SensorControl sensorControl,
                             CheckPathAuton checkPathAuton) {
        this.follower = follower;
        this.motorControl = motorControl;
        this.goalAuton = goalAuton;
        this.goalAutonSolo = goalAutonSolo;
        this.audienceAuton = audienceAuton;
        this.intakeControl = intakeControl;
        this.outtakeControl = outtakeControl;
        this.sensorControl = sensorControl;
        this.turretServoControl = turretServoControl;
        this.checkPathAuton = checkPathAuton;
        IntakeStates.setInitialStates();
        OuttakeStates.setInitialStates();
        ButtonStates.setInitialStates();

        if (GlobalVariables.autonomousMode == AutonomousMode.checkPath) {
            checkPathAuton.prepare();
        } else {
            sensorControl.initLimelight(SensorControl.GOAL_CALIBRATION_PIPELINE);
        }
    }

    public void startAutonomous() {
        started = true;
        switch (GlobalVariables.autonomousMode) {
            case checkPath:
                checkPathAuton.start();
                break;
            case audienceSide:
                audienceAuton.start();
                break;
            case goalSide:
                goalAuton.start();
                break;
            case goalSideSolo:
                goalAutonSolo.start();
                break;
        }
    }

    public void runAutonomous() {
        if (GlobalVariables.autonomousMode == AutonomousMode.checkPath) {
            checkPathAuton.run();
            return;
        }
        sensorControl.updateLocalizer();
        switch (GlobalVariables.autonomousMode) {
            case audienceSide:
                audienceAuton.run();
                break;
            case goalSide:
                goalAuton.run();
                break;
            case goalSideSolo:
                goalAutonSolo.run();
                break;
        }
        updateSubsystems();
        motorControl.setMotors(MotorConstants.notDrive);
        follower.update();
    }

    public boolean isFinished() {
        return GlobalVariables.autonomousMode == AutonomousMode.checkPath && checkPathAuton.isFinished();
    }

    public void stopAutonomous() {
        if (stopped) return;
        stopped = true;
        if (GlobalVariables.autonomousMode == AutonomousMode.checkPath) {
            checkPathAuton.stop();
            return;
        }
        try {
            follower.breakFollowing();
            OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.idle);
            OuttakeStates.setMotorState(OuttakeMotorStates.idle);
            OuttakeStates.setAutoOuttakeFarCloseState(AutoOuttakeFarCloseStates.idle);
            IntakeStates.setAutoIntakeTransferState(AutoIntakeTransferStates.stop);
            IntakeStates.setIntakeMotorState(IntakeMotorStates.idle);
            IntakeStates.setTransferMotorState(TransferMotorStates.idle);
            IntakeStates.setLockServoState(LockServoStates.lock);
            intakeControl.update();
            outtakeControl.update();
        } finally {
            motorControl.setMotorSpeed(MotorConstants.all, 0);
            try {
                motorControl.setMotors(MotorConstants.all);
            } finally {
                if (started) {
                    GlobalVariables.lastPose = sensorControl.getLocalizerPose();
                    GlobalVariables.wasAutonomous = true;
                }
            }
        }
    }

    public void updateSubsystems(){
        intakeControl.update();
        outtakeControl.update();
        turretServoControl.update(); // turret tracking (single-threaded in auto)
//        sensorControl.updateDistance();
//        sensorControl.updateColor();
//        outtakeSlideControl.updateSlidePosition();
    }
}
