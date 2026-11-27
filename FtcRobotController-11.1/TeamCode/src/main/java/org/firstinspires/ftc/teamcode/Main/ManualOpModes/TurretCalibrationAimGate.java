package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretSweepMeasurement;

final class TurretCalibrationAimGate {
    private static final double ENTRY_ERROR_DEG = 1.0;
    private static final double HOLD_ERROR_DEG = 1.5;
    private static final long ENTRY_COVERAGE_NS = 120_000_000L;
    static final long MAX_FRAME_AGE_NS = 150_000_000L;
    static final long MAX_ROW_HOLD_NS = 350_000_000L;
    private static final long NO_CAPTURE = Long.MIN_VALUE;

    private final TurretSweepMeasurement.QuietBaseline baseline =
            new TurretSweepMeasurement.QuietBaseline(220_000_000L, ENTRY_COVERAGE_NS, 3);
    private long lastOpeningCaptureNs = NO_CAPTURE;
    private long entryStartNs = NO_CAPTURE;
    private long lastGoodCaptureNs = NO_CAPTURE;
    private long lastPairedCaptureNs = NO_CAPTURE;
    private double pairedOpeningDeg;
    private double pairedRowDeg;
    private boolean ready;
    private boolean holdingFromRow;

    void reset() {
        baseline.reset();
        lastOpeningCaptureNs = NO_CAPTURE;
        resetLock();
    }

    private void resetLock() {
        entryStartNs = NO_CAPTURE;
        lastGoodCaptureNs = NO_CAPTURE;
        lastPairedCaptureNs = NO_CAPTURE;
        ready = false;
        holdingFromRow = false;
    }

    boolean isHoldingFromRow() {
        return holdingFromRow;
    }

    double confirmedBearing(long nowNs) {
        return baseline.stableMean(nowNs);
    }

    boolean update(long nowNs, boolean enabled, boolean valid, boolean newFrame,
                   double bearingDeg, long captureNs, long earliestCaptureNs) {
        return update(nowNs, enabled, valid, newFrame, bearingDeg, captureNs, earliestCaptureNs,
                false, Double.NaN);
    }

    boolean update(long nowNs, boolean enabled, boolean valid, boolean newFrame,
                   double bearingDeg, long captureNs, long earliestCaptureNs,
                   boolean rowValid, double rowBearingDeg) {
        if (!enabled) {
            reset();
            return false;
        }
        if ((lastGoodCaptureNs != NO_CAPTURE && !isFresh(nowNs, lastGoodCaptureNs, earliestCaptureNs))
                || (holdingFromRow && !isPairRecent(nowNs, earliestCaptureNs))) {
            reset();
        }
        if (!newFrame) return ready;
        if (!valid) {
            if (ready && rowValid && isPairRecent(nowNs, earliestCaptureNs)
                    && isFresh(nowNs, captureNs, earliestCaptureNs) && captureNs > lastGoodCaptureNs) {
                double driftDeg = Math.IEEEremainder(rowBearingDeg - pairedRowDeg, 360.0);
                double projectedOpeningDeg = pairedOpeningDeg + driftDeg;
                if (!Double.isFinite(projectedOpeningDeg) || Math.abs(projectedOpeningDeg) > HOLD_ERROR_DEG) {
                    reset();
                    return false;
                }
                lastGoodCaptureNs = captureNs;
                holdingFromRow = true;
            }
            return ready;
        }

        if (!isFresh(nowNs, captureNs, earliestCaptureNs) || !Double.isFinite(bearingDeg)
                || captureNs < lastGoodCaptureNs || captureNs < lastOpeningCaptureNs) {
            reset();
            return false;
        }
        if (captureNs == lastOpeningCaptureNs || captureNs == lastGoodCaptureNs) return ready;
        baseline.add(captureNs, bearingDeg);
        lastOpeningCaptureNs = captureNs;
        if (Math.abs(bearingDeg) > HOLD_ERROR_DEG) {
            resetLock();
            return false;
        }

        lastGoodCaptureNs = captureNs;
        holdingFromRow = false;
        lastPairedCaptureNs = rowValid && Double.isFinite(rowBearingDeg) ? captureNs : NO_CAPTURE;
        pairedOpeningDeg = bearingDeg;
        pairedRowDeg = rowBearingDeg;
        if (!ready) {
            if (entryStartNs == NO_CAPTURE) entryStartNs = captureNs;
            ready = captureNs - entryStartNs >= ENTRY_COVERAGE_NS
                    && Math.abs(confirmedBearing(nowNs)) <= ENTRY_ERROR_DEG;
        }
        return ready;
    }

    private boolean isPairRecent(long nowNs, long earliestCaptureNs) {
        return lastPairedCaptureNs != NO_CAPTURE && lastPairedCaptureNs >= earliestCaptureNs
                && nowNs - lastPairedCaptureNs >= 0 && nowNs - lastPairedCaptureNs <= MAX_ROW_HOLD_NS;
    }

    private static boolean isFresh(long nowNs, long captureNs, long earliestCaptureNs) {
        return captureNs != NO_CAPTURE && captureNs >= earliestCaptureNs
                && nowNs - captureNs >= 0 && nowNs - captureNs <= MAX_FRAME_AGE_NS;
    }
}
