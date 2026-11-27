package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationMovingShot {
    private static final double MIN_RANGE_IN = 1e-6;

    private TurretCalibrationMovingShot() {}

    static Solution solveAtPose(double goalX, double goalY, double pivotX, double pivotY,
                                double chassisHeadingRad, double measuredTurretYawRad,
                                double fieldVx, double fieldVy, double omega, double flightTimeSec,
                                double lookAheadSec) {
        double dx = goalX - pivotX;
        double dy = goalY - pivotY;
        double turretHeadingRad = chassisHeadingRad + measuredTurretYawRad;
        double relativeBearingDeg = wrapDegrees(Math.atan2(dy, dx) - turretHeadingRad);
        return solve(Math.hypot(dx, dy), relativeBearingDeg, 0, turretHeadingRad, fieldVx, fieldVy,
                flightTimeSec, lookAheadSec, omega);
    }

    /**
     * Estimates a fixed-RPM shot assuming steady field velocity and chassis turn rate.
     * Range is measured from the turret pivot in inches, bearing is left-positive in degrees,
     * and turret heading is the field heading in radians at frame capture. The launcher is
     * treated as coincident with the odometry origin, neglecting offset and tangential velocity.
     */
    static Solution solve(double rangeIn, double bearingDeg, double cameraAgeSec,
                          double turretHeadingRad, double fieldVx, double fieldVy,
                          double flightTimeSec, double lookAheadSec, double omega) {
        if (!Double.isFinite(rangeIn) || rangeIn <= MIN_RANGE_IN
                || !Double.isFinite(bearingDeg) || !Double.isFinite(turretHeadingRad)
                || !Double.isFinite(cameraAgeSec) || cameraAgeSec < 0
                || !Double.isFinite(flightTimeSec) || flightTimeSec <= 0
                || !Double.isFinite(lookAheadSec) || lookAheadSec < 0
                || !Double.isFinite(fieldVx) || !Double.isFinite(fieldVy) || !Double.isFinite(omega)) {
            return Solution.INVALID;
        }
        double cosHeading = Math.cos(turretHeadingRad);
        double sinHeading = Math.sin(turretHeadingRad);
        double forwardSpeed = fieldVx * cosHeading + fieldVy * sinHeading;
        double leftSpeed = -fieldVx * sinHeading + fieldVy * cosHeading;
        double bearingRad = Math.toRadians(bearingDeg);
        double forward = rangeIn * Math.cos(bearingRad);
        double left = rangeIn * Math.sin(bearingRad);
        double currentHorizon = cameraAgeSec + flightTimeSec;
        double currentForward = forward - forwardSpeed * currentHorizon;
        double currentLeft = left - leftSpeed * currentHorizon;
        double futureHorizon = currentHorizon + lookAheadSec;
        double futureForward = forward - forwardSpeed * futureHorizon;
        double futureLeft = left - leftSpeed * futureHorizon;
        double equivalentRange = Math.hypot(currentForward, currentLeft);
        double futureRange = Math.hypot(futureForward, futureLeft);
        double residual = Math.atan2(currentLeft, currentForward) - omega * cameraAgeSec;
        double correction = Math.atan2(futureLeft, futureForward) - omega * (cameraAgeSec + lookAheadSec);
        if (!Double.isFinite(equivalentRange) || equivalentRange <= MIN_RANGE_IN
                || !Double.isFinite(futureRange) || futureRange <= MIN_RANGE_IN
                || !Double.isFinite(residual) || !Double.isFinite(correction)) {
            return Solution.INVALID;
        }
        return new Solution(true, wrapDegrees(residual), wrapDegrees(correction), equivalentRange);
    }

    private static double wrapDegrees(double angleRad) {
        return Math.toDegrees(Math.atan2(Math.sin(angleRad), Math.cos(angleRad)));
    }

    static final class Solution {
        private static final Solution INVALID = new Solution(false, Double.NaN, Double.NaN, Double.NaN);

        final boolean valid;
        final double residualDeg;
        final double correctionDeg;
        final double equivalentRangeIn;

        private Solution(boolean valid, double residualDeg, double correctionDeg, double equivalentRangeIn) {
            this.valid = valid;
            this.residualDeg = residualDeg;
            this.correctionDeg = correctionDeg;
            this.equivalentRangeIn = equivalentRangeIn;
        }
    }
}
