package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationAim {
    private static final double GAIN = 0.75;
    private static final double DEADBAND_DEG = 1.0;
    private static final double COARSE_ERROR_DEG = 4.0;
    private static final long COARSE_INTERVAL_NS = 300_000_000L;
    private static final long SETTLE_INTERVAL_NS = 550_000_000L;

    private TurretCalibrationAim() {}

    static double correctionDegrees(double bearingDeg, double previousCorrectionDeg,
                                    long captureNs, long lastCommandNs) {
        if (!Double.isFinite(bearingDeg) || !Double.isFinite(previousCorrectionDeg)
                || captureNs <= lastCommandNs) return Double.NaN;
        boolean reversing = previousCorrectionDeg != 0
                && Math.signum(previousCorrectionDeg) != Math.signum(bearingDeg);
        boolean coarse = Math.abs(bearingDeg) > COARSE_ERROR_DEG && !reversing;
        long interval = coarse ? COARSE_INTERVAL_NS : SETTLE_INTERVAL_NS;
        if (captureNs - lastCommandNs < interval) return Double.NaN;
        if (Math.abs(bearingDeg) <= DEADBAND_DEG) return 0;
        return bearingDeg * GAIN;
    }
}
