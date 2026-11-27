package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationRpmTrim {
    private static final double MAX_COMMAND_RPM = 6000.0;
    private static final double MAX_TRIM_RPM = 150.0;
    // Repeated cold runs held the 3170 RPM shot speed with a 3200 RPM motor command.
    private static final double COLD_START_TRIM_RPM = 30.0;
    private static final double COLD_START_FRACTION = 0.90;
    private static final double STEP_RPM = 15.0;
    private static final double DEADBAND_RPM = 25.0;
    private static final double SETTLED_HOLD_RPM = 35.0;
    private static final int SETTLED_WINDOWS = 2;
    private static final double MAX_MEASUREMENT_ERROR_FRACTION = 0.08;
    private static final long SPINUP_NS = 2_000_000_000L;
    private static final long WINDOW_NS = 200_000_000L;
    private static final long MAX_SAMPLE_GAP_NS = 150_000_000L;

    private double selectedRpm = Double.NaN;
    private double trimRpm;
    private long startedNs;
    private long lastSampleNs;
    private long windowStartedNs;
    private double windowError;
    private int windowSamples;
    private int settledWindows;
    private boolean settled;

    double update(long nowNs, boolean enabled, boolean loading, double targetRpm,
                  double motorRpm1, double motorRpm2) {
        if (!enabled || !Double.isFinite(targetRpm) || targetRpm <= 0 || targetRpm > MAX_COMMAND_RPM) {
            selectedRpm = Double.NaN;
            trimRpm = 0;
            resetSettling();
            return Double.isFinite(targetRpm) ? Math.max(0, Math.min(MAX_COMMAND_RPM, targetRpm)) : 0;
        }
        if (selectedRpm != targetRpm || nowNs < lastSampleNs) {
            selectedRpm = targetRpm;
            boolean coldCalibratedStart = targetRpm == TurretCalibrationShotRange.RPM
                    && Math.max(Math.abs(motorRpm1), Math.abs(motorRpm2)) < targetRpm * COLD_START_FRACTION;
            trimRpm = coldCalibratedStart ? COLD_START_TRIM_RPM : 0;
            startedNs = nowNs;
            resetSettling();
        }
        long sampleGapNs = nowNs - lastSampleNs;
        lastSampleNs = nowNs;
        double allowedError = targetRpm * MAX_MEASUREMENT_ERROR_FRACTION;
        if (sampleGapNs > MAX_SAMPLE_GAP_NS) resetSettling();
        if (!Double.isFinite(motorRpm1) || !Double.isFinite(motorRpm2)) {
            resetSettling();
            return targetRpm + trimRpm;
        }
        if (loading || nowNs - startedNs < SPINUP_NS) {
            resetWindow();
            settledWindows = 0;
            return targetRpm + trimRpm;
        }
        if (Math.abs(motorRpm1 - targetRpm) > allowedError
                || Math.abs(motorRpm2 - targetRpm) > allowedError) {
            resetSettling();
            return targetRpm + trimRpm;
        }
        if (sampleGapNs == 0 && windowSamples > 0) return targetRpm + trimRpm;

        if (windowSamples == 0) windowStartedNs = nowNs;
        windowError += targetRpm - (motorRpm1 + motorRpm2) / 2.0;
        windowSamples++;
        if (nowNs - windowStartedNs >= WINDOW_NS) {
            double meanError = windowError / windowSamples;
            double deadband = settled ? SETTLED_HOLD_RPM : DEADBAND_RPM;
            if (Math.abs(meanError) > deadband) {
                double candidate = trimRpm + Math.copySign(STEP_RPM, meanError);
                trimRpm = Math.max(-Math.min(MAX_TRIM_RPM, targetRpm),
                        Math.min(Math.min(MAX_TRIM_RPM, MAX_COMMAND_RPM - targetRpm), candidate));
                resetSettling();
            } else if (!settled) {
                settled = ++settledWindows >= SETTLED_WINDOWS;
            }
            resetWindow();
        }
        return targetRpm + trimRpm;
    }

    boolean isSettled() {
        return settled;
    }

    private void resetSettling() {
        settled = false;
        settledWindows = 0;
        resetWindow();
    }

    private void resetWindow() {
        windowError = 0;
        windowSamples = 0;
    }
}
