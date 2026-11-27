package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import java.util.ArrayDeque;

final class TurretCalibrationHeadingHistory {
    private static final long WINDOW_NS = 140_000_000L;
    private static final long MIN_COVERAGE_NS = 60_000_000L;
    private static final long MAX_GAP_NS = 80_000_000L;
    private static final long MAX_EXTRAPOLATION_NS = 75_000_000L;
    private static final int MIN_SAMPLES = 3;
    private static final int MAX_SAMPLES = 32;
    private static final double MAX_RATE_RAD_SEC = Math.toRadians(240);
    private static final double MAX_FIT_ERROR_RAD = Math.toRadians(2.0);

    private final ArrayDeque<Sample> samples = new ArrayDeque<>();

    void add(long captureNs, double worldHeadingRad) {
        if (!Double.isFinite(worldHeadingRad)) {
            reset();
            return;
        }
        Sample last = samples.peekLast();
        double unwrapped = wrap(worldHeadingRad);
        if (last != null) {
            long gapNs = captureNs - last.captureNs;
            if (gapNs == 0) return;
            if (gapNs < 0 || gapNs > MAX_GAP_NS) {
                reset();
            } else {
                unwrapped = last.unwrappedRad + wrap(unwrapped - last.unwrappedRad);
            }
        }
        while (!samples.isEmpty() && (captureNs - samples.getFirst().captureNs > WINDOW_NS
                || samples.size() >= MAX_SAMPLES)) {
            samples.removeFirst();
        }
        samples.addLast(new Sample(captureNs, unwrapped));
    }

    double estimate(long nowNs) {
        if (samples.size() < MIN_SAMPLES) return Double.NaN;
        Sample first = samples.getFirst();
        Sample last = samples.getLast();
        long ageNs = nowNs - last.captureNs;
        if (ageNs < 0 || ageNs > MAX_EXTRAPOLATION_NS
                || last.captureNs - first.captureNs < MIN_COVERAGE_NS) return Double.NaN;
        double timeMean = 0;
        double angleMean = 0;
        for (Sample sample : samples) {
            timeMean += (sample.captureNs - first.captureNs) / 1e9;
            angleMean += sample.unwrappedRad - first.unwrappedRad;
        }
        timeMean /= samples.size();
        angleMean /= samples.size();
        double variance = 0;
        double covariance = 0;
        for (Sample sample : samples) {
            double time = (sample.captureNs - first.captureNs) / 1e9 - timeMean;
            double angle = sample.unwrappedRad - first.unwrappedRad - angleMean;
            variance += time * time;
            covariance += time * angle;
        }
        double slope = covariance / variance;
        if (!Double.isFinite(slope) || Math.abs(slope) > MAX_RATE_RAD_SEC) return Double.NaN;
        for (Sample sample : samples) {
            double time = (sample.captureNs - first.captureNs) / 1e9 - timeMean;
            double angle = sample.unwrappedRad - first.unwrappedRad - angleMean;
            if (Math.abs(angle - slope * time) > MAX_FIT_ERROR_RAD) return Double.NaN;
        }
        return wrap(first.unwrappedRad + angleMean + slope * ((nowNs - first.captureNs) / 1e9 - timeMean));
    }

    void reset() {
        samples.clear();
    }

    private static double wrap(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    private static final class Sample {
        final long captureNs;
        final double unwrappedRad;

        Sample(long captureNs, double unwrappedRad) {
            this.captureNs = captureNs;
            this.unwrappedRad = unwrappedRad;
        }
    }
}
