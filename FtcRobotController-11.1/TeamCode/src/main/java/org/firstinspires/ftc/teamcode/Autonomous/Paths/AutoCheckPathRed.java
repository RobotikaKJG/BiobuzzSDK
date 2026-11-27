package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Autos.CheckPathAuton.CheckPathAuton;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.Main.Dependencies;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;

@Autonomous(name = "Auto Check Path Red", group = "Autonomous")
public class AutoCheckPathRed extends OpMode {
    public static final double PRELOAD_SHOOT_SECONDS = 4.0;
    public static final double LATCH_CLOSE_DELAY_SECONDS = 0.5;
    private CheckPathAuton autonomous;

    // Red faces field +Y (90 degrees), making the pickup toward decreasing X robot-left.
    private static final Pose start = new Pose(56, 8, Math.toRadians(90));
    private static final Pose pickup = new Pose(55, 8, start.getHeading());
    private static final Pose pickupControl1 = new Pose(55, 8, Math.toRadians(0));
    private static final Pose check = new Pose(56.0518, 7.5465, start.getHeading());
    private static final Pose driveupStart = new Pose(56.0518, 7.5465, check.getHeading());
    private static final Pose driveup = new Pose(57, 110, Math.toRadians(90));
    private static final Pose driveupControl1 = new Pose(-20, 95, Math.toRadians(0));
    private static final Pose park = new Pose(50, 60, Math.toRadians(180));

    @Override
    public void init() {
        GlobalVariables.isAutonomous = true;
        GlobalVariables.wasAutonomous = false;
        GlobalVariables.alliance = Alliance.Red;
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

    public static Path pickup() {
        Path path = new Path(new BezierCurve(start, pickupControl1, pickup));
        path.setLinearHeadingInterpolation(start.getHeading(), pickup.getHeading());
        return path;
    }

    public static Path check() {
        Path path = new Path(new BezierLine(pickup, check));
        path.setConstantHeadingInterpolation(check.getHeading());
        return path;
    }

    public static Path driveup() {
        Path path = new Path(new BezierCurve(driveupStart, driveupControl1, driveup));
        path.setLinearHeadingInterpolation(driveupStart.getHeading(), driveup.getHeading());
        return path;
    }

    public static Path parkFromStart() {
        Path path = new Path(new BezierLine(start, park));
        path.setLinearHeadingInterpolation(start.getHeading(), park.getHeading());
        return path;
    }

    public static Path park() {
        Path path = new Path(new BezierLine(driveup, park));
        path.setConstantHeadingInterpolation(park.getHeading());
        return path;
    }
}
