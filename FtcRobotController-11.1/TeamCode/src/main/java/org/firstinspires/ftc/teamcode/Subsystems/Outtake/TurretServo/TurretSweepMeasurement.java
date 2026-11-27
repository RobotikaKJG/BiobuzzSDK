package org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Diagnostic measurement of a turret step from fresh camera bearings.
 *
 * <p>The chassis and goal must remain stationary, and the camera lens must be on
 * the turret axis. A decrease in goal bearing then measures an actual positive
 * turret rotation. Servo commands alone never establish travel or arrival.
 * This class neither controls hardware nor changes any robot calibration.</p>
 */
public final class TurretSweepMeasurement {
    private static final double STABLE_SECONDS = 0.4;
    private static final double MAX_FINAL_SPREAD_DEG = 1.0;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.25;
    private static final double MAX_LAST_SAMPLE_AGE_SECONDS = 0.15;
    private static final double MIN_TRAVEL_DEG = 2.0;
    private static final int MIN_FINAL_SAMPLES = 6;
    private static final int MAX_SAMPLES = 2000;

    private final List<Sample> samples = new ArrayList<>();
    private double startServoPos;
    private double endServoPos;
    private double previousBearingDeg;
    private double observedTravelDeg;
    private long startNs;
    private String error = "Start a measured turret step first";

    /** Start immediately before issuing the new servo command, at a quiet pose. */
    public void start(long nowNs, double startBearingDeg, double startServoPos, double endServoPos) {
        samples.clear();
        error = null;
        this.startNs = nowNs;
        this.startServoPos = startServoPos;
        this.endServoPos = endServoPos;
        this.previousBearingDeg = startBearingDeg;
        observedTravelDeg = 0;
        if (!Double.isFinite(startBearingDeg) || !Double.isFinite(startServoPos)
                || !Double.isFinite(endServoPos) || startServoPos < 0 || startServoPos > 1
                || endServoPos < 0 || endServoPos > 1
                || Math.abs(endServoPos - startServoPos) < 1e-6) {
            error = "Need a finite bearing and two distinct valid servo positions";
            return;
        }
        samples.add(new Sample(nowNs, 0));
    }

    /** Add each fresh, valid camera frame once, using one monotonic clock. */
    public void add(long nowNs, double bearingDeg) {
        if (error != null) return;
        Sample previous = samples.get(samples.size() - 1);
        double gap = (nowNs - previous.timeNs) / 1e9;
        if (!Double.isFinite(bearingDeg) || gap <= 0 || gap > MAX_SAMPLE_GAP_SECONDS) {
            error = "Need finite camera bearings with increasing timestamps and no long gaps";
            return;
        }
        double change = normalize(previousBearingDeg - bearingDeg);
        if (!Double.isFinite(change) || Math.abs(change) > 90 || samples.size() >= MAX_SAMPLES) {
            error = "Camera bearing jumped or measurement ran too long; repeat the step";
            return;
        }
        observedTravelDeg += change;
        samples.add(new Sample(nowNs, observedTravelDeg));
        previousBearingDeg = bearingDeg;
    }

    /**
     * Inspect the collected step. It may be called repeatedly while collecting.
     * The last 0.4 seconds must be quiet, fresh, and inside the final 5% band.
     */
    public Result finish(long nowNs) {
        if (error != null) return Result.unavailable(error);
        Sample last = samples.get(samples.size() - 1);
        double ageSec = (nowNs - last.timeNs) / 1e9;
        if (ageSec < 0 || ageSec > MAX_LAST_SAMPLE_AGE_SECONDS) {
            return Result.unavailable("Need a fresh camera sample at measurement finish");
        }
        if ((last.timeNs - startNs) / 1e9 < STABLE_SECONDS) {
            return Result.unavailable("Collect movement followed by at least 0.4 seconds at rest");
        }
        long windowStart = last.timeNs - (long) (STABLE_SECONDS * 1e9);
        int first = samples.size() - 1;
        // Include the sample just before the boundary to demonstrate full coverage.
        while (first > 0 && samples.get(first).timeNs > windowStart) first--;
        int count = samples.size() - first;
        if (count < MIN_FINAL_SAMPLES) {
            return Result.unavailable("Need more fresh frames across the final quiet window");
        }
        double[] finalAngles = new double[count];
        for (int i = 0; i < count; i++) finalAngles[i] = samples.get(first + i).travelDeg;
        Arrays.sort(finalAngles);
        double spread = finalAngles[count - 1] - finalAngles[0];
        if (spread > MAX_FINAL_SPREAD_DEG) {
            return Result.unavailable("Turret or camera estimate is still moving/noisy");
        }
        double travel = count % 2 == 0
                ? (finalAngles[count / 2 - 1] + finalAngles[count / 2]) / 2
                : finalAngles[count / 2];
        if (Math.abs(travel) < MIN_TRAVEL_DEG) {
            return Result.unavailable("Need at least 2 degrees of observed movement");
        }

        double band = Math.abs(travel) * 0.05;
        int lastOutside = -1;
        for (int i = 0; i < samples.size(); i++) {
            if (Math.abs(samples.get(i).travelDeg - travel) > band) lastOutside = i;
        }
        if (lastOutside < 0 || lastOutside >= samples.size() - 1) {
            return Result.unavailable("Final camera angle has not settled within its 5% band");
        }
        Sample before = samples.get(lastOutside);
        Sample after = samples.get(lastOutside + 1);
        double beforeError = Math.abs(before.travelDeg - travel);
        double afterError = Math.abs(after.travelDeg - travel);
        double fraction = (beforeError - band) / (beforeError - afterError);
        double time95 = (before.timeNs - startNs
                + fraction * (after.timeNs - before.timeNs)) / 1e9;
        if (!Double.isFinite(time95) || time95 <= 0
                || (last.timeNs - startNs) / 1e9 - time95 < STABLE_SECONDS) {
            return Result.unavailable("Collect at least 0.4 seconds inside the final 5% band");
        }
        // Use the observed 95% travel, rather than full travel divided by t95.
        // The latter overstates the constant-speed rate by about 5% even with no lag.
        double effectiveRate = 0.95 * Math.abs(travel) / time95;
        return new Result(true, "Measured step; repeat both directions with chassis and goal still",
                travel, travel / (endServoPos - startServoPos), time95, effectiveRate, spread);
    }

    private static double normalize(double degrees) {
        double wrapped = degrees % 360;
        if (wrapped > 180) wrapped -= 360;
        if (wrapped < -180) wrapped += 360;
        return wrapped;
    }

    private static final class Sample {
        final long timeNs;
        final double travelDeg;
        Sample(long timeNs, double travelDeg) {
            this.timeNs = timeNs;
            this.travelDeg = travelDeg;
        }
    }

    /**
     * Proves a quiet starting bearing from camera observations rather than from
     * time elapsed since the last command. The rolling window can become quiet
     * again after a movement; callers reset it whenever they issue a new command.
     */
    public static final class QuietBaseline {
        private static final long MAX_GAP_NS = 150_000_000L;
        private final long windowNs;
        private final long minimumCoverageNs;
        private final int minimumSamples;
        private final List<Sample> observations = new ArrayList<>();
        private double previousBearingDeg;

        public QuietBaseline() {
            this(600_000_000L, 400_000_000L, MIN_FINAL_SAMPLES);
        }

        public QuietBaseline(long windowNs, long minimumCoverageNs, int minimumSamples) {
            this.windowNs = windowNs;
            this.minimumCoverageNs = minimumCoverageNs;
            this.minimumSamples = minimumSamples;
        }

        public void reset() {
            observations.clear();
            previousBearingDeg = Double.NaN;
        }

        /** Fresh capture timestamps must increase; duplicates do not prove rest. */
        public void add(long captureNs, double bearingDeg) {
            if (!Double.isFinite(bearingDeg)) {
                reset();
                return;
            }
            double unwrapped = normalize(bearingDeg);
            if (!observations.isEmpty()) {
                Sample last = observations.get(observations.size() - 1);
                long gap = captureNs - last.timeNs;
                if (gap <= 0) {
                    reset();
                    return;
                }
                if (gap > MAX_GAP_NS) {
                    reset();
                } else {
                    double change = normalize(bearingDeg - previousBearingDeg);
                    if (!Double.isFinite(change)) {
                        reset();
                        return;
                    }
                    if (Math.abs(change) > 90) {
                        reset();
                    } else {
                        unwrapped = last.travelDeg + change;
                    }
                }
            }
            observations.add(new Sample(captureNs, unwrapped));
            previousBearingDeg = bearingDeg;
            while (!observations.isEmpty()
                    && captureNs - observations.get(0).timeNs > windowNs) {
                observations.remove(0);
            }
        }

        /** Returns an angular mean only with enough recent, quiet coverage. */
        public double stableMean(long nowNs) {
            if (observations.size() < minimumSamples) return Double.NaN;
            Sample first = observations.get(0);
            Sample last = observations.get(observations.size() - 1);
            long age = nowNs - last.timeNs;
            if (age < 0 || age > MAX_GAP_NS
                    || last.timeNs - first.timeNs < minimumCoverageNs) return Double.NaN;
            double minimum = Double.POSITIVE_INFINITY;
            double maximum = Double.NEGATIVE_INFINITY;
            double sum = 0;
            for (Sample observation : observations) {
                minimum = Math.min(minimum, observation.travelDeg);
                maximum = Math.max(maximum, observation.travelDeg);
                sum += observation.travelDeg;
            }
            if (maximum - minimum > MAX_FINAL_SPREAD_DEG) return Double.NaN;
            return normalize(sum / observations.size());
        }
    }

    public static final class Result {
        public final boolean valid;
        public final String status;
        public final double observedTravelDeg;
        public final double degreesPerServoUnit;
        public final double timeTo95Sec;
        public final double effectiveDegreesPerSec;
        public final double finalSpreadDeg;

        private Result(boolean valid, String status, double observedTravelDeg,
                       double degreesPerServoUnit, double timeTo95Sec,
                       double effectiveDegreesPerSec, double finalSpreadDeg) {
            this.valid = valid;
            this.status = status;
            this.observedTravelDeg = observedTravelDeg;
            this.degreesPerServoUnit = degreesPerServoUnit;
            this.timeTo95Sec = timeTo95Sec;
            this.effectiveDegreesPerSec = effectiveDegreesPerSec;
            this.finalSpreadDeg = finalSpreadDeg;
        }

        private static Result unavailable(String status) {
            return new Result(false, status, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN);
        }
    }
}
