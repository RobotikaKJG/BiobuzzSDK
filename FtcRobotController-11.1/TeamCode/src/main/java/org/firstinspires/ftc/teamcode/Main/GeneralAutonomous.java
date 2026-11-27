package org.firstinspires.ftc.teamcode.Main;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Autonomous.AutonomousControl;
import org.firstinspires.ftc.teamcode.Autonomous.SelectStartVariables;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorConstants;


@Autonomous
public class GeneralAutonomous extends LinearOpMode {

    AutonomousDependencies dependencies;
    private AutonomousControl autonomousControl;

    @Override
    public void runOpMode() {
        try {
            if (!initialise()) return;

            while (!isStarted() && !isStopRequested()) {
                updateAutonData();
            }
            if (isStopRequested()) return;

            boolean previousTriangle = gamepad1.triangle;
            begin();
            dependencies.shooterLogger.start("GeneralAutonomous");

            LoopTimer loopTimer = new LoopTimer(10);
            long lastTelemetryMs = 0;
            while (opModeIsActive()) {
                long startNs = System.nanoTime();

                autonomousControl.runAutonomous();

                // Shooter telemetry (autonomous is single-threaded, so sample here).
                dependencies.shooterLogger.sample();

                loopTimer.record(System.nanoTime() - startNs);

                long nowMs = System.currentTimeMillis();
                if (nowMs - lastTelemetryMs >= 150) {
                    telemetry.addData("outtake vel", dependencies.motorControl.getMotorVelocity(MotorConstants.outtake1));
                    telemetry.addData("Auto loop avg (ms, last 10)", "%.2f", loopTimer.getAvgMs());
                    telemetry.update();
                    lastTelemetryMs = nowMs;
                }

                boolean trianglePressed = gamepad1.triangle;
                if ((trianglePressed && !previousTriangle) || autonomousControl.isFinished())
                    break;
                previousTriangle = trianglePressed;
            }
        } finally {
            try {
                if (autonomousControl != null) autonomousControl.stopAutonomous();
            } finally {
                if (dependencies != null) dependencies.shooterLogger.stop();
            }
        }
    }

    private boolean initialise() {
        SelectStartVariables selectStartVariables = new SelectStartVariables(gamepad1, telemetry,
                () -> !isStopRequested() && !isStarted());
        if (!selectStartVariables.isSelectionComplete()) return false;

        //Needs to be set to false for SensorControl initialisation through AutonomousDependencies
        GlobalVariables.wasAutonomous = false;
        GlobalVariables.isAutonomous = true;
        GlobalVariables.subCycles = false;

        dependencies = new AutonomousDependencies(hardwareMap, gamepad1,gamepad2, telemetry);

        autonomousControl = dependencies.autonomousControl;

        return true;
    }

    private void updateAutonData() {
        telemetry.addData("Alliance:", GlobalVariables.alliance);

        telemetry.addLine(" ");
        dependencies.sensorControl.updateLocalizer();
        telemetry.addData("yaw", dependencies.sensorControl.getLocalizerAngle());
        telemetry.addData("outtake vel", dependencies.motorControl.getMotorVelocity(MotorConstants.outtake1));

        //telemetry.addData("Current position: ",aprilTagCameraControl.getCurrentPosition());
        telemetry.update();
        // Slow down CPU cycles
        sleep(100);
    }

    private void begin() {
        autonomousControl.startAutonomous();
    }
}
