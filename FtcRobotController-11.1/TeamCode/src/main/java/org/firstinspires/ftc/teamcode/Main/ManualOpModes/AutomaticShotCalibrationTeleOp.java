package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalCameraPreview;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.ControlThread;
import org.firstinspires.ftc.teamcode.Main.Dependencies;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;
import org.firstinspires.ftc.teamcode.Main.IterativeController;
import org.firstinspires.ftc.teamcode.Main.TurretThread;
import org.firstinspires.ftc.teamcode.Subsystems.Drivebase.DrivebaseController;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeConstants;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.OuttakeStates;

import java.util.List;

/** Collects stationary distance/RPM samples using the normal manual feed controls. */
@TeleOp(name = "Automatic Shot Calibration", group = "Tuning")
public final class AutomaticShotCalibrationTeleOp extends LinearOpMode {
    private static final double RPM_STEP = 50.0;
    // The configured 1:1 Yellow Jacket flywheel motors are rated at 6000 RPM.
    private static final double MOTOR_RATED_RPM = 6000.0;
    private static final long TELEMETRY_INTERVAL_MS = 100;

    @Override
    public void runOpMode() throws InterruptedException {
        Alliance alliance = Alliance.Red;
        // Choose before constructing Dependencies: its vision and pose initialization
        // use the alliance. Initialization after START is acceptable for a tuning mode.
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) alliance = Alliance.Red;
            if (gamepad1.dpad_right) alliance = Alliance.Blue;
            telemetry.addLine("D-pad left: Red | D-pad right: Blue; select before START");
            telemetry.addData("Calibration alliance", alliance);
            telemetry.addLine("Triangle +50 RPM / Cross -50 RPM; neither button shoots");
            telemetry.addLine("Left trigger: flywheel on/off | Left bumper: shoot/cancel");
            telemetry.addLine("Right trigger: intake/stop | Tape distance and slow-motion video required");
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        GlobalVariables.isAutonomous = false;
        GlobalVariables.subCycles = false;
        GlobalVariables.hang = false;
        GlobalVariables.alliance = alliance;
        GlobalVariables.rpmOffset = 0;

        double originalRpm = OuttakeConstants.outtakeRpm;
        double limitRpm = Double.isFinite(AutomaticShootConfig.maximumRpm)
                && AutomaticShootConfig.maximumRpm > 0
                ? Math.min(MOTOR_RATED_RPM, AutomaticShootConfig.maximumRpm) : MOTOR_RATED_RPM;
        double[] recordedRpm = AutomaticShootConfig.rpm;
        double initialRpm = recordedRpm != null && recordedRpm.length > 0
                && Double.isFinite(recordedRpm[0]) && recordedRpm[0] > 0
                ? recordedRpm[0] : originalRpm;
        double selectedRpm = Double.isFinite(initialRpm)
                ? clamp(initialRpm, 0, limitRpm) : 0;
        Dependencies dependencies = new Dependencies(hardwareMap, gamepad1, gamepad2, telemetry);
        IterativeController controller = new IterativeController(dependencies);
        dependencies.sensorControl.configureCameraForAutomaticShooting(true);
        dependencies.sensorControl.setGoalClusterOverride(alliance == Alliance.Red ? 34 : 0);
        dependencies.sensorControl.setMinimumGoalCalibrationTags(1);
        DrivebaseController drivebase = dependencies.createDrivebaseController();
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        LynxModule.BulkCachingMode[] previousModes = new LynxModule.BulkCachingMode[hubs.size()];
        for (int i = 0; i < hubs.size(); i++) {
            previousModes[i] = hubs.get(i).getBulkCachingMode();
            hubs.get(i).setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        ControlThread controlThread = new ControlThread(this, hubs, controller);
        // Cross adjusts RPM here, so camera-refresh-on-Cross must remain disabled.
        TurretThread turretThread = new TurretThread(this, dependencies.sensorControl,
                dependencies.turretServoControl, gamepad1, gamepad2, false);
        boolean previousTriangle = gamepad1.triangle;
        boolean previousCross = gamepad1.cross;
        long lastTelemetryMs = 0;
        try {
            OuttakeConstants.outtakeRpm = selectedRpm;
            dependencies.servoControl.setServoStartPos();
            if (isStopRequested()) return;
            dependencies.shooterLogger.start("AutomaticShotCalibrationTeleOp");
            controlThread.start();
            turretThread.start();
            while (opModeIsActive()) {
                long startNs = System.nanoTime();
                boolean triangle = gamepad1.triangle;
                boolean cross = gamepad1.cross;
                int steps = (triangle && !previousTriangle ? 1 : 0)
                        - (cross && !previousCross ? 1 : 0);
                if (steps != 0) {
                    selectedRpm = clamp(selectedRpm + steps * RPM_STEP, 0, limitRpm);
                    OuttakeConstants.outtakeRpm = selectedRpm;
                }
                previousTriangle = triangle;
                previousCross = cross;

                // The turret thread alone updates localization; the main thread owns drive.
                drivebase.updateState();
                dependencies.motorControl.setMotors(MotorConstants.allDrive);

                long nowMs = System.currentTimeMillis();
                if (nowMs - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
                    SensorControl.ShotObservation observation = dependencies.sensorControl.getShotObservation();
                    GoalCameraPreview.Result preview = dependencies.sensorControl
                            .getGoalCameraCalibrationPreview(alliance == Alliance.Red ? 34
                                    : dependencies.sensorControl.getActiveGoalFirstTag());
                    double ticksToRpm = 60.0 / MotorConstants.OUTTAKE_TICKS_PER_REVOLUTION;
                    telemetry.addData("Alliance", alliance);
                    telemetry.addLine("Triangle +50 RPM / Cross -50 RPM");
                    telemetry.addLine("Left trigger: spin toggle | Left bumper: manual shoot/cancel");
                    telemetry.addLine("Right trigger: intake/stop; use Driver Station STOP to finish");
                    telemetry.addData("Selected RPM", "%.0f (limit %.0f)", selectedRpm, limitRpm);
                    telemetry.addData("Commanded RPM", "1=%.0f 2=%.0f",
                            dependencies.motorControl.getLastCommandedVelocity(MotorConstants.outtake1) * ticksToRpm,
                            dependencies.motorControl.getLastCommandedVelocity(MotorConstants.outtake2) * ticksToRpm);
                    telemetry.addData("Actual motor RPM", "1=%.0f 2=%.0f",
                            dependencies.motorControl.getMotorRPM(MotorConstants.outtake1),
                            dependencies.motorControl.getMotorRPM(MotorConstants.outtake2));
                    telemetry.addData("Estimated robot-center range (in)", "%.2f",
                            dependencies.sensorControl.getDistanceFromLocalizer());
                    telemetry.addLine("Table distance: measure horizontally from release point with a tape");
                    telemetry.addData("Observed opening height (in)", "%.2f", observation.goalHeightIn);
                    telemetry.addData("Goal vision", dependencies.sensorControl.getGoalVisionStatus());
                    telemetry.addData("Unconfirmed camera preview", preview.status);
                    telemetry.addData("Preview pivot range / opening height (cm)", "%.1f / %.1f",
                            preview.horizontalRangeIn * 2.54, preview.openingHeightIn * 2.54);
                    telemetry.addData("Turret command / target (deg)", "%.1f / %.1f",
                            dependencies.turretServoControl.getTurretAngleDeg(),
                            dependencies.turretServoControl.getTargetAngleDeg());
                    telemetry.addData("Flywheel / feed state", "%s / %s",
                            OuttakeStates.getMotorState(), OuttakeStates.getAutoCycleShootState());
                    telemetry.addLine("Record actual RPM after recovery; measure release/flight time from video");
                    if (controlThread.getErrorCount() > 0) {
                        telemetry.addData("Control error", controlThread.getLastError());
                    }
                    if (turretThread.getErrorCount() > 0) {
                        telemetry.addData("Turret error", turretThread.getLastError());
                    }
                    telemetry.update();
                    lastTelemetryMs = nowMs;
                }
                long remainingMs = (2_000_000L - (System.nanoTime() - startNs)) / 1_000_000L;
                if (remainingMs > 0) sleep(remainingMs);
            }
        } finally {
            controlThread.stopLoop();
            turretThread.stopLoop();
            controlThread.interrupt();
            turretThread.interrupt();
            boolean interrupted = false;
            try { controlThread.join(500); } catch (InterruptedException ignored) { interrupted = true; }
            try { turretThread.join(500); } catch (InterruptedException ignored) { interrupted = true; }
            try {
                dependencies.motorControl.setMotorSpeed(MotorConstants.all, 0);
                dependencies.motorControl.setMotors(MotorConstants.all);
            } finally {
                dependencies.shooterLogger.stop();
                OuttakeConstants.outtakeRpm = originalRpm;
                for (int i = 0; i < hubs.size(); i++) hubs.get(i).setBulkCachingMode(previousModes[i]);
                if (interrupted) Thread.currentThread().interrupt();
            }
        }
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
