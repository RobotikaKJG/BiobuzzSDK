package org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot;

/**
 * Constant-velocity lead for a fixed-elevation launcher using measured stationary
 * range/RPM/flight-time samples. No RPM or flight time is extrapolated.
 *
 * <p>The stationary samples must be collected with the same fixed elevation,
 * release height, ball and goal height. For each candidate stationary shot, the
 * ball inherits the launcher's field velocity; its relative horizontal travel is
 * therefore the goal displacement minus that velocity times flight time.</p>
 */
public final class ShotSolver {
    private static final int MAX_ITERATIONS = 30;
    private static final double MAX_RESIDUAL_INCHES = 0.1;
    private static final double RANGE_ROUNDOFF_INCHES = 1e-9;
    private static final double STATIONARY_SPEED_INCHES_PER_SEC = 1.0;
    private static final double STATIONARY_TURN_RAD_PER_SEC = Math.toRadians(2.0);

    private ShotSolver() {}

    /**
     * Inputs use field inches, CCW-positive heading/rate, and field inches/second.
     * Returned angleDeg is the robot-relative turret command to issue now,
     * BEFORE mechanical trim. It subtracts the predicted chassis heading when
     * the command takes effect, so chassis rotation over the measured effective
     * command-response horizon is compensated. Future heading also projects the
     * launcher offset and its velocity over that horizon. That horizon is not
     * a feeder delay: this solution is recomputed continuously, including while
     * balls are already in transit. A zero horizon solves for the current state.
     *
     * <p>This models constant translation and chassis turn rate. Acceleration,
     * freshness, actual turret settling and flywheel speed belong to the caller's
     * continuously evaluated firing interlock.</p>
     */
    public static Solution solve(double x, double y, double heading,
                                 double vx, double vy, double signedOmega,
                                 double goalX, double goalY, double goalHeight) {
        if (!AutomaticShootConfig.calibrationConfirmed) {
            return Solution.invalid("Shooting calibration not confirmed");
        }
        if (!finite(x, y, heading, vx, vy, signedOmega, goalX, goalY, goalHeight)) {
            return Solution.invalid("Invalid pose, motion or goal observation");
        }
        Calibration calibration = new Calibration();
        String error = calibration.validationError();
        if (error != null) return Solution.invalid(error);

        if (Math.abs(goalHeight - calibration.goalHeight) > calibration.heightTolerance) {
            return Solution.invalid("Goal height outside calibrated tolerance");
        }
        double speed = Math.hypot(vx, vy);
        if (speed > calibration.maxSpeed || Math.abs(signedOmega) > calibration.maxTurnRate) {
            return Solution.invalid("Robot motion exceeds calibrated limits");
        }
        if (!calibration.motionAllowed && (speed > STATIONARY_SPEED_INCHES_PER_SEC
                || Math.abs(signedOmega) > STATIONARY_TURN_RAD_PER_SEC)) {
            return Solution.invalid("Moving shots not enabled");
        }

        // Predict the state where continuously issued aim/RPM commands take effect.
        // Feeder transit is deliberately excluded; adding it every update would
        // double-lead balls whose feed command was issued on an earlier update.
        double releaseHeading = heading + signedOmega * calibration.commandLatency;
        double cos = Math.cos(releaseHeading);
        double sin = Math.sin(releaseHeading);
        double offsetX = cos * calibration.forward - sin * calibration.left;
        double offsetY = sin * calibration.forward + cos * calibration.left;
        double releaseX = x + vx * calibration.commandLatency + offsetX;
        double releaseY = y + vy * calibration.commandLatency + offsetY;
        // Chassis rotation gives an offset launcher additional tangential velocity.
        double launchVx = vx - signedOmega * offsetY;
        double launchVy = vy + signedOmega * offsetX;
        double dx = goalX - releaseX;
        double dy = goalY - releaseY;
        if (!finite(releaseX, releaseY, launchVx, launchVy, dx, dy)) {
            return Solution.invalid("Predicted release geometry is invalid");
        }

        // Boundary seeding can find a valid moving shot whose raw range is just
        // outside the table. Every sampled and returned range remains in the table.
        double distance = clamp(Math.hypot(dx, dy), calibration.distances[0],
                calibration.distances[calibration.distances.length - 1]);
        for (int iteration = 0; iteration < MAX_ITERATIONS; iteration++) {
            Sample sample = calibration.sample(distance);
            if (sample == null) return Solution.invalid("Shot distance outside calibrated range");
            double aimX = dx - launchVx * sample.flightTime;
            double aimY = dy - launchVy * sample.flightTime;
            double requiredDistance = Math.hypot(aimX, aimY);
            if (!Double.isFinite(requiredDistance) || requiredDistance <= 0) {
                return Solution.invalid("Invalid compensated shot distance");
            }
            if (!calibration.contains(requiredDistance)) {
                return Solution.invalid("Shot distance outside calibrated range");
            }
            requiredDistance = clamp(requiredDistance, calibration.distances[0],
                    calibration.distances[calibration.distances.length - 1]);
            if (Math.abs(requiredDistance - distance) <= MAX_RESIDUAL_INCHES) {
                // Re-sample at the final range and verify its actual residual,
                // rather than returning the preceding iteration's RPM/time.
                Sample finalSample = calibration.sample(requiredDistance);
                double finalAimX = dx - launchVx * finalSample.flightTime;
                double finalAimY = dy - launchVy * finalSample.flightTime;
                double finalResidual = Math.abs(Math.hypot(finalAimX, finalAimY) - requiredDistance);
                if (finalResidual > MAX_RESIDUAL_INCHES) {
                    distance = requiredDistance;
                    continue;
                }
                double angle = Math.toDegrees(normalize(Math.atan2(finalAimY, finalAimX)
                        - releaseHeading));
                if (!Double.isFinite(angle)) return Solution.invalid("Invalid turret bearing");
                return new Solution(true, "Shot solution valid", angle, requiredDistance,
                        finalSample.rpm, finalSample.flightTime);
            }
            distance = requiredDistance;
        }
        return Solution.invalid("Motion solution did not converge");
    }

    public static final class Solution {
        public final boolean valid;
        public final String reason;
        public final double angleDeg;
        public final double distanceInches;
        public final double rpm;
        public final double flightTimeSec;

        private Solution(boolean valid, String reason, double angleDeg,
                         double distanceInches, double rpm, double flightTimeSec) {
            this.valid = valid;
            this.reason = reason;
            this.angleDeg = angleDeg;
            this.distanceInches = distanceInches;
            this.rpm = rpm;
            this.flightTimeSec = flightTimeSec;
        }

        public static Solution invalid(String reason) {
            return new Solution(false, reason, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        }
    }

    private static final class Calibration {
        final double[] distances = copy(AutomaticShootConfig.distanceInches);
        final double[] rpms = copy(AutomaticShootConfig.rpm);
        final double[] times = copy(AutomaticShootConfig.flightTimeSec);
        final double goalHeight = AutomaticShootConfig.calibrationGoalHeightInches;
        final double heightTolerance = AutomaticShootConfig.goalHeightToleranceInches;
        final double commandLatency = AutomaticShootConfig.commandLatencySec;
        final double forward = AutomaticShootConfig.shooterForwardInches;
        final double left = AutomaticShootConfig.shooterLeftInches;
        final double maxSpeed = AutomaticShootConfig.maxRobotSpeedInchesPerSec;
        final double maxTurnRate = AutomaticShootConfig.maxAngularSpeedRadPerSec;
        final double maxRpm = AutomaticShootConfig.maximumRpm;
        final boolean motionAllowed = AutomaticShootConfig.motionAllowed;

        String validationError() {
            if (distances == null || rpms == null || times == null || distances.length < 2
                    || distances.length != rpms.length || distances.length != times.length) {
                return "Need matching distance, RPM and flight-time tables with at least two rows";
            }
            if (!finite(goalHeight, heightTolerance, commandLatency, forward, left,
                    maxSpeed, maxTurnRate, maxRpm)
                    || goalHeight <= 0 || heightTolerance < 0 || commandLatency < 0
                    || maxSpeed <= 0 || maxTurnRate <= 0 || maxRpm <= 0) {
                return "Missing or invalid launcher calibration or motion limits";
            }
            for (int i = 0; i < distances.length; i++) {
                if (!finite(distances[i], rpms[i], times[i])
                        || distances[i] <= 0 || rpms[i] <= 0 || times[i] <= 0
                        || rpms[i] > maxRpm || (i > 0 && distances[i] <= distances[i - 1])) {
                    return "Shot table must contain increasing positive distances and valid RPM/flight times";
                }
            }
            return null;
        }

        boolean contains(double distance) {
            return distance >= distances[0] - RANGE_ROUNDOFF_INCHES
                    && distance <= distances[distances.length - 1] + RANGE_ROUNDOFF_INCHES;
        }

        Sample sample(double distance) {
            if (!contains(distance)) return null;
            distance = clamp(distance, distances[0], distances[distances.length - 1]);
            int end = 1;
            while (end < distances.length - 1 && distances[end] < distance) end++;
            double fraction = (distance - distances[end - 1]) / (distances[end] - distances[end - 1]);
            return new Sample(rpms[end - 1] + fraction * (rpms[end] - rpms[end - 1]),
                    times[end - 1] + fraction * (times[end] - times[end - 1]));
        }
    }

    private static final class Sample {
        final double rpm;
        final double flightTime;

        Sample(double rpm, double flightTime) {
            this.rpm = rpm;
            this.flightTime = flightTime;
        }
    }

    private static double[] copy(double[] array) { return array == null ? null : array.clone(); }

    private static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double normalize(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
