package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

/**
 * A simple OpMode to move the robot one inch forward slowly using Pedro Pathing and Pinpoint.
 * This is useful for verifying localizer scale and basic follower functionality.
 */
@TeleOp(name = "Move One Inch Forward", group = "Tuning")
public class MoveOneInchForward extends LinearOpMode {
    private Follower follower;

    @Override
    public void runOpMode() {
        // Initialize the follower using the project's Constants
        follower = Constants.createFollower(hardwareMap);

        // Set the starting pose to (0,0,0) to make the relative movement easy to track
        follower.setStartingPose(new Pose(0, 0, 0));

        // Create a path for 1 inch forward along the X axis
        PathChain forwardPath = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(0, 0, 0), new Pose(0, 5, 0)))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        telemetry.addLine("Ready. Press PLAY to move 1 inch forward slowly.");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Start following the path
            follower.followPath(forwardPath, 0.4, true);

            // Keep updating the follower until it reaches the destination or OpMode stops
            while (opModeIsActive() && follower.isBusy()) {
                follower.update();

                telemetry.addData("Status", "Moving 1 inch forward...");
                telemetry.addData("Current X", "%.2f", follower.getPose().getX());
                telemetry.addData("Current Y", "%.2f", follower.getPose().getY());
                telemetry.addData("Heading", "%.2f", Math.toDegrees(follower.getPose().getHeading()));
                telemetry.update();
            }

            // Stop the follower's motor output
            follower.breakFollowing();
            telemetry.addLine("Movement Complete.");
            telemetry.update();
            
            // Stay active so telemetry can be read
            while (opModeIsActive()) {
                follower.update();
            }
        }
    }
}
