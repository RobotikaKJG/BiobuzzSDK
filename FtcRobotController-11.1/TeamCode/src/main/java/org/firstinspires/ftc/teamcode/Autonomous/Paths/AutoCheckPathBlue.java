package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.geometry.Pose;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Autos.CheckPathAuton.CheckPathAuton;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.Dependencies;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;

@Autonomous(name = "Auto Check Path Blue", group = "Autonomous")
public class AutoCheckPathBlue extends OpMode {
    public static final double INITIAL_WAIT_SECONDS = 15.0;
    public static final double PRELOAD_SHOOT_SECONDS = 3.0;
    public static final double LATCH_CLOSE_DELAY_SECONDS = 0.5;
    public static final double X_MOVE_INCHES = 1.0;
    private static final Pose start = new Pose(85.5, 133.5, Math.toRadians(0));
    private CheckPathAuton autonomous;

    @Override
    public void init() {
        GlobalVariables.isAutonomous = true;
        GlobalVariables.wasAutonomous = false;
        GlobalVariables.alliance = Alliance.Blue;
        GlobalVariables.far = true;
        GlobalVariables.subCycles = false;
        Dependencies dependencies = new Dependencies(hardwareMap, gamepad1, gamepad2, telemetry);
        autonomous = new CheckPathAuton(dependencies, dependencies.createIntakeControl(),
                dependencies.createOuttakeControl());
        autonomous.prepare();
    }

    @Override
    public void start() {
        autonomous.start();
    }

    @Override
    public void loop() {
        autonomous.run();
        if (autonomous.isFinished()) requestOpModeStop();
    }

    @Override
    public void stop() {
        if (autonomous != null) autonomous.stop();
    }

    public static Pose getStartPose() {
        return new Pose(start.getX(), start.getY(), start.getHeading());
    }

    public static Path moveAlongX() {
        Pose end = new Pose(start.getX() + X_MOVE_INCHES, start.getY(), start.getHeading());
        Path path = new Path(new BezierLine(start, end));
        path.setConstantHeadingInterpolation(start.getHeading());
        return path;
    }
}
