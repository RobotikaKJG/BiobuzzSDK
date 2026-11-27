package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationFieldGoal {
    private static final int LOCAL_SAMPLES = 3;
    private static final int RECOVERY_SAMPLES = 6;
    private static final long MAX_GAP_NS = 150_000_000L;
    private static final double CANDIDATE_SPREAD_IN = 3.0;
    private static final double LOCAL_RADIUS_IN = 6.0;
    private static final double MAX_STEP_IN = 0.25;
    private static final double MAX_NUDGE_IN_PER_SEC = 8.0;
    private static final double NUDGE_FRACTION = 0.2;
    private static final long NO_CAPTURE = Long.MIN_VALUE;

    private final double[] pendingX = new double[RECOVERY_SAMPLES];
    private final double[] pendingY = new double[RECOVERY_SAMPLES];
    private int pendingCount;
    private int nextIndex;
    private long lastCandidateNs = NO_CAPTURE;
    private long lastAcceptedCaptureNs;
    private double goalXIn = Double.NaN;
    private double goalYIn = Double.NaN;

    boolean observe(long captureNs, double xIn, double yIn) {
        if (captureNs == NO_CAPTURE || captureNs <= lastCandidateNs) return false;
        long gapNs = lastCandidateNs == NO_CAPTURE ? 0 : captureNs - lastCandidateNs;
        lastCandidateNs = captureNs;
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn)) {
            clearCandidates();
            return false;
        }
        if (gapNs > MAX_GAP_NS || gapNs < 0 || !agreesWithPending(xIn, yIn)) clearCandidates();

        pendingX[nextIndex] = xIn;
        pendingY[nextIndex] = yIn;
        nextIndex = (nextIndex + 1) % RECOVERY_SAMPLES;
        pendingCount = Math.min(pendingCount + 1, RECOVERY_SAMPLES);
        if (pendingCount < LOCAL_SAMPLES) return false;

        if (!hasGoal()) {
            goalXIn = mean(pendingX, LOCAL_SAMPLES);
            goalYIn = mean(pendingY, LOCAL_SAMPLES);
            lastAcceptedCaptureNs = captureNs;
            return true;
        }

        boolean locallyConsistent = true;
        for (int offset = 1; offset <= LOCAL_SAMPLES; offset++) {
            int index = pendingIndex(offset);
            if (Math.hypot(pendingX[index] - goalXIn, pendingY[index] - goalYIn) > LOCAL_RADIUS_IN) {
                locallyConsistent = false;
                break;
            }
        }
        int required = locallyConsistent ? LOCAL_SAMPLES : RECOVERY_SAMPLES;
        if (pendingCount < required) return false;

        double dx = mean(pendingX, required) - goalXIn;
        double dy = mean(pendingY, required) - goalYIn;
        double distance = Math.hypot(dx, dy);
        if (distance > 0 && Double.isFinite(distance)) {
            double step = Math.min(distance * NUDGE_FRACTION,
                    Math.min(MAX_STEP_IN, MAX_NUDGE_IN_PER_SEC * (gapNs / 1e9)));
            goalXIn += dx / distance * step;
            goalYIn += dy / distance * step;
        }
        if (locallyConsistent) lastAcceptedCaptureNs = captureNs;
        return locallyConsistent;
    }

    boolean hasGoal() {
        return Double.isFinite(goalXIn) && Double.isFinite(goalYIn);
    }

    double getXIn() { return goalXIn; }

    double getYIn() { return goalYIn; }

    long getLastAcceptedCaptureNs() { return lastAcceptedCaptureNs; }

    void reset() {
        clearCandidates();
        lastCandidateNs = NO_CAPTURE;
        lastAcceptedCaptureNs = 0;
        goalXIn = Double.NaN;
        goalYIn = Double.NaN;
    }

    private void clearCandidates() {
        pendingCount = 0;
        nextIndex = 0;
    }

    private int pendingIndex(int offset) {
        return (nextIndex + RECOVERY_SAMPLES - offset) % RECOVERY_SAMPLES;
    }

    private boolean agreesWithPending(double xIn, double yIn) {
        for (int offset = 1; offset <= pendingCount; offset++) {
            int index = pendingIndex(offset);
            if (Math.hypot(pendingX[index] - xIn, pendingY[index] - yIn) > CANDIDATE_SPREAD_IN) {
                return false;
            }
        }
        return true;
    }

    private double mean(double[] coordinates, int count) {
        double anchor = coordinates[pendingIndex(1)];
        double offsetMean = 0;
        for (int offset = 2; offset <= count; offset++) {
            offsetMean += (coordinates[pendingIndex(offset)] - anchor) / count;
        }
        return anchor + offsetMean;
    }
}
