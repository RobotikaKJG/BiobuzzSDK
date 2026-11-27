package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationRpmGate {
    private static final double QUALIFY_FRACTION = 0.02;
    private static final double HOLD_FRACTION = 0.03;
    // Include the 2914 RPM encoder reading seen under load at the 3170 RPM setting.
    private static final double TIMED_BATCH_FRACTION = 0.085;
    private static final long QUALIFY_NS = 150_000_000L;
    private static final long OPEN_LATCH_REQUALIFY_NS = 60_000_000L;
    private static final long MAX_SAMPLE_GAP_NS = 150_000_000L;

    private double previousTarget = Double.NaN;
    private long lastSampleNs;
    private long qualifyingSinceNs;
    private boolean qualifying;
    private boolean ready;

    static boolean isUsableDuringBatch(double targetRpm, double motorRpm1, double motorRpm2) {
        return Double.isFinite(targetRpm) && targetRpm > 0
                && Math.max(Math.abs(motorRpm1 - targetRpm), Math.abs(motorRpm2 - targetRpm))
                <= targetRpm * TIMED_BATCH_FRACTION;
    }

    boolean update(long nowNs, boolean enabled, boolean latchOpen,
                   double targetRpm, double motorRpm1, double motorRpm2) {
        if (!enabled || !Double.isFinite(targetRpm) || targetRpm <= 0
                || !Double.isFinite(motorRpm1) || !Double.isFinite(motorRpm2)) {
            previousTarget = Double.NaN;
            ready = false;
            qualifying = false;
            return false;
        }

        long gapNs = nowNs - lastSampleNs;
        if (previousTarget != targetRpm || gapNs < 0 || gapNs > MAX_SAMPLE_GAP_NS) {
            ready = false;
            qualifying = false;
        }
        previousTarget = targetRpm;
        lastSampleNs = nowNs;

        double error = Math.max(Math.abs(motorRpm1 - targetRpm), Math.abs(motorRpm2 - targetRpm));
        if (ready) {
            ready = error <= targetRpm * HOLD_FRACTION;
        } else if (error <= targetRpm * QUALIFY_FRACTION) {
            if (!qualifying) qualifyingSinceNs = nowNs;
            qualifying = true;
            long requiredNs = latchOpen ? OPEN_LATCH_REQUALIFY_NS : QUALIFY_NS;
            ready = nowNs - qualifyingSinceNs >= requiredNs;
        } else {
            qualifying = false;
        }
        if (ready) qualifying = false;
        return ready;
    }
}
