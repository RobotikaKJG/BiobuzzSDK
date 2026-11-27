package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

/** Empirical feeding limits for the 3170 RPM red-goal calibration. */
final class TurretCalibrationShotRange {
    static final double RPM = 3170.0;
    // The 90 cm tape setup read about 109 cm on the camera. Moving 31 cm nearer
    // scored at the same RPM. The 78 cm camera cutoff is provisional until measured there.
    static final double STATIONARY_MIN_CM = 109.0 - 31.0;
    // Round up from the 111.1 cm maximum logged at the original scoring setup.
    static final double STATIONARY_MAX_CM = 112.0;
    private static final double MOVING_MIN_CM = 104.0;
    private static final double MOVING_MAX_CM = 114.0;
    private static final double MIN_GOAL_HEIGHT_IN = 147.0 / 2.54;
    private static final double MAX_GOAL_HEIGHT_IN = 155.0 / 2.54;
    private static final long NO_CAPTURE = Long.MIN_VALUE;

    private long captureNs = NO_CAPTURE;
    private double rangeIn;
    private double heightIn;

    void observeStationary(boolean stationary, boolean newFrame, boolean openingValid,
                           long frameCaptureNs, double horizontalRangeIn, double openingHeightIn) {
        if (!stationary) {
            captureNs = NO_CAPTURE;
            return;
        }
        if (!newFrame || !openingValid || frameCaptureNs == captureNs) return;
        if (frameCaptureNs < captureNs) {
            captureNs = NO_CAPTURE;
            return;
        }
        captureNs = frameCaptureNs;
        rangeIn = horizontalRangeIn;
        heightIn = openingHeightIn;
    }

    Status stationaryStatus(long nowNs, long earliestCaptureNs, boolean holdingAimFromRow, double rpm) {
        if (rpm != RPM) return Status.WRONG_RPM;
        long maxAgeNs = holdingAimFromRow
                ? TurretCalibrationAimGate.MAX_ROW_HOLD_NS : TurretCalibrationAimGate.MAX_FRAME_AGE_NS;
        if (captureNs == NO_CAPTURE || captureNs < earliestCaptureNs || nowNs < captureNs
                || nowNs - captureNs > maxAgeNs || !Double.isFinite(rangeIn) || rangeIn <= 0) {
            return Status.WAITING_FOR_RANGE;
        }
        if (!isExpectedGoalHeight(heightIn)) return Status.WRONG_GOAL_HEIGHT;
        if (rangeIn < STATIONARY_MIN_CM / 2.54) return Status.TOO_CLOSE;
        if (rangeIn > STATIONARY_MAX_CM / 2.54) return Status.TOO_FAR;
        return Status.READY;
    }

    static boolean allowsMoving(double equivalentRangeIn, double openingHeightIn) {
        // Only the original distance has a flight-time measurement for motion compensation.
        return equivalentRangeIn >= MOVING_MIN_CM / 2.54 && equivalentRangeIn <= MOVING_MAX_CM / 2.54
                && isExpectedGoalHeight(openingHeightIn);
    }

    private static boolean isExpectedGoalHeight(double heightIn) {
        return heightIn >= MIN_GOAL_HEIGHT_IN && heightIn <= MAX_GOAL_HEIGHT_IN;
    }

    enum Status {
        READY("Range ready"),
        WRONG_RPM("Select 3170 RPM for auto feed"),
        WAITING_FOR_RANGE("Waiting for fresh red goal range"),
        WRONG_GOAL_HEIGHT("Opening outside calibrated height"),
        TOO_CLOSE("Too close to clear the bottom lip"),
        TOO_FAR("Beyond the tested stationary range");

        final String description;

        Status(String description) {
            this.description = description;
        }
    }
}
