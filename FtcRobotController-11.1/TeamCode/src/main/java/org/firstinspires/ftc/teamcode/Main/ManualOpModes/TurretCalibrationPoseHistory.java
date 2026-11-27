package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import java.util.ArrayDeque;

final class TurretCalibrationPoseHistory {
    private static final long MAX_GAP_NS = 100_000_000L;
    private static final long RETENTION_NS = 500_000_000L;
    private static final int MAX_SAMPLES = 32;

    private final ArrayDeque<Sample> samples = new ArrayDeque<>();

    void add(long nowNs, double x, double y, double headingRad) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingRad)) {
            reset();
            return;
        }
        if (!samples.isEmpty()) {
            long gapNs = nowNs - samples.getLast().timeNs;
            if (gapNs <= 0 || gapNs > MAX_GAP_NS) reset();
        }
        while (!samples.isEmpty() && (samples.size() >= MAX_SAMPLES
                || nowNs - samples.getFirst().timeNs > RETENTION_NS)) {
            samples.removeFirst();
        }
        samples.addLast(new Sample(nowNs, x, y, wrap(headingRad)));
    }

    Sample at(long captureNs) {
        if (samples.isEmpty() || captureNs < samples.getFirst().timeNs
                || captureNs > samples.getLast().timeNs) return null;
        Sample before = null;
        for (Sample after : samples) {
            if (captureNs == after.timeNs) return after;
            if (captureNs < after.timeNs && before != null) {
                long gapNs = after.timeNs - before.timeNs;
                if (gapNs <= 0 || gapNs > MAX_GAP_NS) return null;
                double fraction = (double) (captureNs - before.timeNs) / gapNs;
                double headingRad = before.headingRad + wrap(after.headingRad - before.headingRad) * fraction;
                return new Sample(captureNs, interpolate(before.x, after.x, fraction),
                        interpolate(before.y, after.y, fraction), wrap(headingRad));
            }
            before = after;
        }
        return null;
    }

    void reset() {
        samples.clear();
    }

    private static double interpolate(double before, double after, double fraction) {
        return before * (1 - fraction) + after * fraction;
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    static final class Sample {
        private final long timeNs;
        final double x;
        final double y;
        final double headingRad;

        private Sample(long timeNs, double x, double y, double headingRad) {
            this.timeNs = timeNs;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
        }
    }
}
