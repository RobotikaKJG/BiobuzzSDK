package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationMovingAim {
    private static final double ENTER_DEG = 1.0;
    private static final double HOLD_DEG = 1.5;
    private static final long MIN_COVERAGE_NS = 25_000_000L;
    private static final long MAX_FRAME_AGE_NS = 150_000_000L;
    private static final long NO_CAPTURE = Long.MIN_VALUE;

    private long firstCaptureNs = NO_CAPTURE;
    private long lastCaptureNs = NO_CAPTURE;
    private boolean ready;

    boolean update(long nowNs, boolean admissible, boolean newFrame, long captureNs,
                   double currentResidualDeg) {
        if (!admissible || !Double.isFinite(currentResidualDeg)
                || Math.abs(currentResidualDeg) > (ready ? HOLD_DEG : ENTER_DEG)) {
            reset();
            return false;
        }
        if (lastCaptureNs != NO_CAPTURE && !fresh(nowNs, lastCaptureNs)) reset();
        if (!newFrame) return ready;

        if (!fresh(nowNs, captureNs) || (lastCaptureNs != NO_CAPTURE && captureNs < lastCaptureNs)) {
            reset();
            return false;
        }
        if (captureNs == lastCaptureNs) return ready;
        if (!ready && firstCaptureNs != NO_CAPTURE && !fresh(nowNs, firstCaptureNs)) {
            firstCaptureNs = lastCaptureNs;
        }
        if (firstCaptureNs == NO_CAPTURE) {
            if (Math.abs(currentResidualDeg) > ENTER_DEG) return false;
            firstCaptureNs = captureNs;
        }
        lastCaptureNs = captureNs;
        ready |= captureNs - firstCaptureNs >= MIN_COVERAGE_NS;
        return ready;
    }

    void reset() {
        firstCaptureNs = NO_CAPTURE;
        lastCaptureNs = NO_CAPTURE;
        ready = false;
    }

    private static boolean fresh(long nowNs, long captureNs) {
        return captureNs != NO_CAPTURE && nowNs - captureNs >= 0 && nowNs - captureNs <= MAX_FRAME_AGE_NS;
    }
}
