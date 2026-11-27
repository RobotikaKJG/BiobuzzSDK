package org.firstinspires.ftc.teamcode.Main;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.EdgeDetection;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.GamepadIndexValues;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoBildaIndicator;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.Main.ShooterTelemetry.RemoteControl;
import org.firstinspires.ftc.teamcode.Main.ShooterTelemetry.ShooterLogger;
import org.firstinspires.ftc.teamcode.Subsystems.Control.ButtonStates;
import org.firstinspires.ftc.teamcode.Subsystems.Control.ButtonControl;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootController;

/**
 * Body of the CONTROL loop (runs on {@link ControlThread}). Handles every
 * non-drive, non-turret subsystem: gamepad edge detection, LED, buttons, intake,
 * outtake, and the single batched {@code setMotors(notDrive)} write (motors 4..7).
 *
 * The drivebase runs on the main OpMode thread (DrivebaseController, motors 0..3);
 * the turret + localizer run on {@link TurretThread}. This class therefore no
 * longer touches the drive motors, the turret servos, or the localizer.
 */
public class IterativeController {
    private final LoopTimer logTimer = new LoopTimer(100);
    private final MotorControl motorControl;
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;
    private final Gamepad currentGamepad1 = new Gamepad();
    private final Gamepad prevGamepad1 = new Gamepad();
    private final Gamepad currentGamepad2 = new Gamepad();
    private final Gamepad prevGamepad2 = new Gamepad();
    private final EdgeDetection edgeDetection;
    private final ButtonControl buttonControl;
    private final OuttakeControl outtakeControl;
    private final IntakeControl intakeControl;
    private final ShooterLogger shooterLogger;
    private final AutomaticShootController automaticShoot;
    private final Runnable feedInterlock;
    private GoBildaIndicator.Color lastColor = null;

    public IterativeController(Dependencies dependencies) {
        this(dependencies, false);
    }

    public IterativeController(Dependencies dependencies, boolean automaticShooting) {
        gamepad1 = dependencies.gamepad1;
        gamepad2 = dependencies.gamepad2;
        edgeDetection = dependencies.edgeDetection;
        motorControl = dependencies.motorControl;
        currentGamepad1.copy(this.gamepad1);
        prevGamepad1.copy(currentGamepad1);
        currentGamepad2.copy(this.gamepad2);
        prevGamepad2.copy(currentGamepad2);
        buttonControl = dependencies.createSubsystemControl();
        outtakeControl = dependencies.createOuttakeControl();
        intakeControl = dependencies.createIntakeControl();
        shooterLogger = dependencies.shooterLogger;
        automaticShoot = dependencies.automaticShootController;
        feedInterlock = automaticShoot::enforceFeedInterlock;

        dependencies.sensorControl.initLimelight(SensorControl.GOAL_CALIBRATION_PIPELINE);

        IntakeStates.setInitialStates();
        OuttakeStates.setInitialStates();
        ButtonStates.setInitialStates();
        automaticShoot.reset(automaticShooting);
    }

    public void TeleOp() {
        updateCommonValues();

        if (edgeDetection.rising(GamepadIndexValues.rightStickButton))
            GlobalVariables.far = !GlobalVariables.far;

        if (automaticShoot.isAutomaticMode()) {
            if (edgeDetection.rising(GamepadIndexValues.share)) {
                automaticShoot.setArmed(!automaticShoot.isArmed());
            }
            if (edgeDetection.rising(GamepadIndexValues.leftBumper)
                    || edgeDetection.rising(GamepadIndexValues.leftTrigger)
                    || edgeDetection.rising(GamepadIndexValues.dpadUp)) {
                automaticShoot.setArmed(false);
            }
        }
        buttonControl.update(automaticShoot.isAutomaticMode());
        if (automaticShoot.isAutomaticMode()) {
            automaticShoot.update();
            outtakeControl.update();
            intakeControl.update(feedInterlock);
        } else {
            intakeControl.update();
            outtakeControl.update();
        }

        // Drive motors (0..3) are written by the drive loop; write everything else here.
        motorControl.setMotors(MotorConstants.notDrive);

        // Shooter telemetry: sample after all writes so velocities/states reflect this
        // iteration. Reads hit this loop's bulk-cache snapshot; non-blocking, never throws.
        long logStart = System.nanoTime();
        shooterLogger.sample();
        logTimer.record(System.nanoTime() - logStart);
    }

    public double getAvgLoggingMs() { return logTimer.getAvgMs(); }

    private void updateCommonValues() {
        prevGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
        RemoteControl.mergeInto(currentGamepad1);
        edgeDetection.refreshGamepad1Index(currentGamepad1, prevGamepad1);

        prevGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);
        edgeDetection.refreshGamepad2Index(currentGamepad2, prevGamepad2);
        // localizer.update() + heading reset moved to TurretThread (owns the localizer).
    }
}
