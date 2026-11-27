package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationTracking {
    private static final int REQUIRED_ANCHOR_SAMPLES = 3;
    private static final long MAX_SAMPLE_GAP_NS = 300_000_000L;
    private static final long MAX_ANCHOR_SPAN_NS = 250_000_000L;
    private static final double ANCHOR_SPREAD_RAD = Math.toRadians(2.5);
    private static final double MAX_SETTLED_MISMATCH_RAD = Math.toRadians(6);
    private static final double MAX_PLAUSIBLE_YAW_RAD = Math.toRadians(150);
    private static final long NO_CAPTURE = Long.MIN_VALUE;

    private long lastCaptureNs = NO_CAPTURE;
    private long firstCandidateNs;
    private double firstCandidateAxis;
    private double minCandidateOffset;
    private double maxCandidateOffset;
    private double candidateOffsetSum;
    private int candidateCount;
    private double fieldRowAxis = Double.NaN;

    /** Returns the observed turret yaw, positive left, once the field row orientation is known. */
    double observe(long captureNs, double chassisHeadingRad, double settledTurretYawRad, double rowAxisDeg) {
        if (captureNs == NO_CAPTURE || !Double.isFinite(chassisHeadingRad) || !Double.isFinite(rowAxisDeg)
                || (!Double.isNaN(settledTurretYawRad)
                && Math.abs(settledTurretYawRad) > MAX_PLAUSIBLE_YAW_RAD)) {
            reset();
            return Double.NaN;
        }
        if (lastCaptureNs != NO_CAPTURE) {
            if (captureNs == lastCaptureNs) return Double.NaN;
            if (captureNs < lastCaptureNs) {
                reset();
            } else if (captureNs - lastCaptureNs > MAX_SAMPLE_GAP_NS) {
                // The field row stays fixed across a camera gap. Only the incomplete seed expires.
                candidateCount = 0;
            }
        }
        lastCaptureNs = captureNs;

        // The measured row axis still excludes the turret's relative yaw.
        double observedAxis = normalize(normalize(chassisHeadingRad) + Math.toRadians(rowAxisDeg));
        if (Double.isFinite(fieldRowAxis)) {
            double inferredYaw = normalize(fieldRowAxis - observedAxis);
            if (Math.abs(inferredYaw) <= MAX_PLAUSIBLE_YAW_RAD
                    && (!Double.isFinite(settledTurretYawRad)
                    || Math.abs(normalize(inferredYaw - settledTurretYawRad)) <= MAX_SETTLED_MISMATCH_RAD)) {
                return inferredYaw;
            }
            fieldRowAxis = Double.NaN;
            candidateCount = 0;
        }

        if (!Double.isFinite(settledTurretYawRad)) {
            candidateCount = 0;
            return Double.NaN;
        }
        double candidateAxis = normalize(observedAxis + settledTurretYawRad);
        addCandidate(captureNs, candidateAxis);
        return Double.isFinite(fieldRowAxis) ? normalize(fieldRowAxis - observedAxis) : Double.NaN;
    }

    void reset() {
        lastCaptureNs = NO_CAPTURE;
        candidateCount = 0;
        fieldRowAxis = Double.NaN;
    }

    private void addCandidate(long captureNs, double axis) {
        if (candidateCount == 0 || captureNs - firstCandidateNs > MAX_ANCHOR_SPAN_NS) {
            startCandidates(captureNs, axis);
            return;
        }
        double offset = normalize(axis - firstCandidateAxis);
        double newMin = Math.min(minCandidateOffset, offset);
        double newMax = Math.max(maxCandidateOffset, offset);
        if (newMax - newMin > ANCHOR_SPREAD_RAD + 1e-12) {
            startCandidates(captureNs, axis);
            return;
        }
        minCandidateOffset = newMin;
        maxCandidateOffset = newMax;
        candidateOffsetSum += offset;
        if (++candidateCount == REQUIRED_ANCHOR_SAMPLES) {
            fieldRowAxis = normalize(firstCandidateAxis + candidateOffsetSum / candidateCount);
            candidateCount = 0;
        }
    }

    private void startCandidates(long captureNs, double axis) {
        firstCandidateNs = captureNs;
        firstCandidateAxis = axis;
        minCandidateOffset = 0;
        maxCandidateOffset = 0;
        candidateOffsetSum = 0;
        candidateCount = 1;
    }

    private static double normalize(double radians) {
        return Math.IEEEremainder(radians, 2 * Math.PI);
    }
}
