package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import java.util.ArrayDeque;

final class TurretCalibrationStillness {
    private static final long WINDOW_NS = 200_000_000L;
    private static final long MIN_COVERAGE_NS = 100_000_000L;
    private static final long MAX_GAP_NS = 150_000_000L;
    private static final double MAX_STILL_IN_PER_SEC = 1.0;
    private static final double MAX_ENTRY_RAD_PER_SEC = 0.05;
    private static final double MAX_HOLD_RAD_PER_SEC = 0.08;
    private static final double MAX_IMMEDIATE_IN_PER_SEC = 2.0;
    private static final double MAX_IMMEDIATE_RAD_PER_SEC = 0.20;
    private static final long NO_SAMPLE = Long.MIN_VALUE;

    private final ArrayDeque<Interval> intervals = new ArrayDeque<>();
    private long previousSampleNs = NO_SAMPLE;
    private boolean ready;

    boolean update(long nowNs, boolean eligible, double vx, double vy, double omega) {
        if (!eligible || !Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)
                || Math.hypot(vx, vy) > MAX_IMMEDIATE_IN_PER_SEC
                || Math.abs(omega) > MAX_IMMEDIATE_RAD_PER_SEC) {
            reset();
            return false;
        }
        if (previousSampleNs == NO_SAMPLE || nowNs <= previousSampleNs
                || nowNs - previousSampleNs > MAX_GAP_NS) {
            reset();
            previousSampleNs = nowNs;
            return false;
        }

        intervals.addLast(new Interval(previousSampleNs, nowNs, vx, vy, omega));
        previousSampleNs = nowNs;
        long cutoffNs = nowNs - WINDOW_NS;
        while (intervals.getFirst().endNs <= cutoffNs) intervals.removeFirst();

        long coverageNs = nowNs - Math.max(cutoffNs, intervals.getFirst().startNs);
        if (coverageNs < MIN_COVERAGE_NS) return false;

        double averageVx = 0;
        double averageVy = 0;
        double averageOmega = 0;
        for (Interval interval : intervals) {
            double weight = (interval.endNs - Math.max(cutoffNs, interval.startNs)) / (double) coverageNs;
            averageVx += interval.vx * weight;
            averageVy += interval.vy * weight;
            averageOmega += interval.omega * weight;
        }
        double angularLimit = ready ? MAX_HOLD_RAD_PER_SEC : MAX_ENTRY_RAD_PER_SEC;
        ready = Math.hypot(averageVx, averageVy) <= MAX_STILL_IN_PER_SEC
                && Math.abs(averageOmega) <= angularLimit;
        return ready;
    }

    private void reset() {
        intervals.clear();
        previousSampleNs = NO_SAMPLE;
        ready = false;
    }

    private static final class Interval {
        final long startNs;
        final long endNs;
        final double vx;
        final double vy;
        final double omega;

        Interval(long startNs, long endNs, double vx, double vy, double omega) {
            this.startNs = startNs;
            this.endNs = endNs;
            this.vx = vx;
            this.vy = vy;
            this.omega = omega;
        }
    }
}
