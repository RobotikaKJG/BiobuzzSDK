import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.AutomaticShootConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.ShotSolver;

/** Host-side numerical regression checks; all calibration here is synthetic test data. */
public final class ShotSolverTest {
    private static int checks;

    public static void main(String[] args) {
        reset();
        AutomaticShootConfig.calibrationConfirmed = false;
        invalid(solve(0, 0, 0, 100, 0, 40), "unconfirmed calibration");

        reset();
        ShotSolver.Solution stationary = solve(0, 0, 0, 100, 0, 40);
        valid(stationary, "stationary solution");
        near(stationary.angleDeg, 0, 1e-10, "stationary yaw");
        near(stationary.distanceInches, 100, 1e-10, "stationary distance");
        near(stationary.rpm, 3600, 1e-10, "RPM interpolation");
        near(stationary.flightTimeSec, .7, 1e-10, "time interpolation");

        // A continuous current-state solution must not repeatedly add feeder
        // transit time to a ball whose feed command has already occurred.
        AutomaticShootConfig.commandLatencySec = 0;
        AutomaticShootConfig.flightTimeSec = new double[]{.5, .5, .5};
        ShotSolver.Solution currentResponse = ShotSolver.solve(1, 0, 0,
                10, 0, 0, 100, 0, 40);
        valid(currentResponse, "instantaneous continuously tracked response");
        near(currentResponse.distanceInches, 94, .1,
                "zero command horizon uses current range minus inherited flight velocity");
        AutomaticShootConfig.commandLatencySec = .1;
        ShotSolver.Solution delayedResponse = ShotSolver.solve(1, 0, 0,
                10, 0, 0, 100, 0, 40);
        valid(delayedResponse, "measured command-response horizon");
        near(delayedResponse.distanceInches, 93, .1,
                "only command response latency adds prediction displacement");
        reset();

        ShotSolver.Solution lateral = solve(0, 10, 0, 100, 0, 40);
        valid(lateral, "lateral lead");
        check(lateral.angleDeg < -4, "lead opposes lateral robot velocity");
        // The launcher's inherited velocity plus relative projectile motion
        // should reconstruct the goal displacement at the returned flight time.
        double angle = Math.toRadians(lateral.angleDeg);
        near(Math.cos(angle) * lateral.distanceInches, 100, .1, "lateral horizontal intercept");
        near(1 + 10 * lateral.flightTimeSec + Math.sin(angle) * lateral.distanceInches,
                0, .1, "lateral vertical intercept");

        ShotSolver.Solution approaching = solve(10, 0, 0, 100, 0, 40);
        ShotSolver.Solution receding = solve(-10, 0, 0, 100, 0, 40);
        valid(approaching, "approaching solution");
        valid(receding, "receding solution");
        near(approaching.distanceInches, 97 / 1.05, .1, "approaching effective range");
        near(receding.distanceInches, 103 / .95, .1, "receding effective range");
        check(approaching.rpm < stationary.rpm && receding.rpm > stationary.rpm,
                "longitudinal velocity changes RPM in the correct direction");

        AutomaticShootConfig.commandLatencySec = 0;
        ShotSolver.Solution spinning = solve(0, 0, 1, 100, 0, 40);
        valid(spinning, "pure chassis spin at launcher origin");
        near(spinning.angleDeg, 0, 1e-10, "pure spin preserves required field yaw");
        ShotSolver.Solution rotatedRobot = ShotSolver.solve(0, 0, Math.PI / 2,
                0, 0, 1, 100, 0, 40);
        valid(rotatedRobot, "rotated robot frame");
        near(rotatedRobot.angleDeg, -90, 1e-10, "bearing subtracts current chassis heading");

        AutomaticShootConfig.commandLatencySec = .1;
        ShotSolver.Solution delayedCounterclockwise = solve(0, 0, 1, 100, 0, 40);
        ShotSolver.Solution delayedClockwise = solve(0, 0, -1, 100, 0, 40);
        valid(delayedCounterclockwise, "CCW turn during command response");
        valid(delayedClockwise, "CW turn during command response");
        near(delayedCounterclockwise.angleDeg, -Math.toDegrees(.1), 1e-10,
                "CCW heading prediction compensates command latency");
        near(delayedClockwise.angleDeg, Math.toDegrees(.1), 1e-10,
                "CW heading prediction compensates command latency");

        AutomaticShootConfig.shooterForwardInches = 10;
        ShotSolver.Solution counterclockwise = solve(0, 0, 1, 100, 0, 40);
        ShotSolver.Solution clockwise = solve(0, 0, -1, 100, 0, 40);
        valid(counterclockwise, "offset launcher CCW motion");
        valid(clockwise, "offset launcher CW motion");
        check(counterclockwise.angleDeg < 0 && clockwise.angleDeg > 0,
                "offset tangential lead uses signed angular velocity");
        near(counterclockwise.angleDeg, -clockwise.angleDeg, 1e-10, "turn symmetry");
        near(counterclockwise.distanceInches, clockwise.distanceInches, 1e-10,
                "turn range symmetry");

        reset();
        invalid(solve(0, 0, 0, 30, 0, 40), "range below table");
        invalid(solve(0, 0, 0, 130, 0, 40), "range above table");
        valid(solve(10, 0, 0, 125, 0, 40), "motion brings effective range into table");
        invalid(solve(0, 0, 0, 100, 0, 42), "goal height changed");
        invalid(solve(Double.NaN, 0, 0, 100, 0, 40), "NaN motion");
        invalid(solve(0, 0, Double.POSITIVE_INFINITY, 100, 0, 40), "infinite turn rate");
        invalid(solve(101, 0, 0, 100, 0, 40), "speed exceeds limit");
        invalid(solve(0, 0, 3, 100, 0, 40), "turn rate exceeds limit");
        AutomaticShootConfig.motionAllowed = false;
        invalid(solve(10, 0, 0, 100, 0, 40), "moving shots disabled");
        invalid(solve(0, 0, .1, 100, 0, 40), "turning shots disabled");
        valid(solve(0, 0, 0, 100, 0, 40), "stationary shots still enabled");

        reset();
        AutomaticShootConfig.distanceInches = new double[]{80, 40, 120};
        invalid(solve(0, 0, 0, 100, 0, 40), "unordered range table");
        reset();
        AutomaticShootConfig.rpm = new double[]{2400};
        invalid(solve(0, 0, 0, 100, 0, 40), "mismatched table sizes");
        reset();
        AutomaticShootConfig.flightTimeSec = new double[]{.4, Double.NaN, .8};
        invalid(solve(0, 0, 0, 100, 0, 40), "NaN flight time");
        reset();
        AutomaticShootConfig.maximumRpm = 3000;
        invalid(solve(0, 0, 0, 100, 0, 40), "calibrated RPM exceeds bound");
        reset();
        AutomaticShootConfig.shooterForwardInches = Double.NaN;
        invalid(solve(0, 0, 0, 100, 0, 40), "unmeasured launcher geometry");
        reset();
        AutomaticShootConfig.commandLatencySec = -.1;
        invalid(solve(0, 0, 0, 100, 0, 40), "negative command latency");
        reset();
        AutomaticShootConfig.commandLatencySec = Double.NaN;
        invalid(solve(0, 0, 0, 100, 0, 40), "unmeasured command response latency");
        reset();
        AutomaticShootConfig.distanceInches = null;
        invalid(solve(0, 0, 0, 100, 0, 40), "null table");

        reset();
        AutomaticShootConfig.commandLatencySec = 0;
        AutomaticShootConfig.flightTimeSec = new double[]{.6, 1.4, 2.2};
        ShotSolver.Solution divergent = solve(50, 0, 0, 200, 0, 40);
        invalid(divergent, "non-convergent intercept");
        check(divergent.reason.contains("converge"), "non-convergence diagnostic");

        System.out.println("ShotSolver: " + checks + " checks passed");
    }

    private static void reset() {
        AutomaticShootConfig.calibrationConfirmed = true;
        AutomaticShootConfig.distanceInches = new double[]{40, 80, 120};
        AutomaticShootConfig.rpm = new double[]{2400, 3200, 4000};
        AutomaticShootConfig.flightTimeSec = new double[]{.4, .6, .8};
        AutomaticShootConfig.calibrationGoalHeightInches = 40;
        AutomaticShootConfig.goalHeightToleranceInches = 1;
        AutomaticShootConfig.commandLatencySec = .1;
        AutomaticShootConfig.shooterForwardInches = 0;
        AutomaticShootConfig.shooterLeftInches = 0;
        AutomaticShootConfig.maxRobotSpeedInchesPerSec = 100;
        AutomaticShootConfig.maxAngularSpeedRadPerSec = 2;
        AutomaticShootConfig.maximumRpm = 6000;
        AutomaticShootConfig.motionAllowed = true;
    }

    private static ShotSolver.Solution solve(double vx, double vy, double omega,
                                             double goalX, double goalY, double goalHeight) {
        return ShotSolver.solve(0, 0, 0, vx, vy, omega, goalX, goalY, goalHeight);
    }

    private static void valid(ShotSolver.Solution solution, String message) {
        check(solution.valid, message + ": " + solution.reason);
    }

    private static void invalid(ShotSolver.Solution solution, String message) {
        check(!solution.valid, message);
        check(Double.isNaN(solution.rpm) && Double.isNaN(solution.angleDeg),
                "invalid solution does not expose an actuator command: " + message);
    }

    private static void near(double actual, double expected, double tolerance, String message) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) <= tolerance,
                message + " expected=" + expected + " actual=" + actual);
    }

    private static void check(boolean result, String message) {
        checks++;
        if (!result) throw new AssertionError(message);
    }
}
