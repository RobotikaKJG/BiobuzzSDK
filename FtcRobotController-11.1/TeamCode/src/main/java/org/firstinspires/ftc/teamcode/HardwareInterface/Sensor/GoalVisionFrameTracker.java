package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Tracks fresh camera frames independently of repeated HTTP receipts. Single-thread owned. */
public final class GoalVisionFrameTracker {
    private static final double MAX_AGE_MS = 150.0;

    private double cameraTimestamp = Double.NaN;
    private double initialAgeMs = Double.POSITIVE_INFINITY;
    private long receivedNs;

    /**
     * Accepts a new camera timestamp only when its measured total age is within bounds.
     * A timestamp rollback is a new frame, allowing recovery after a camera reboot.
     */
    public boolean accept(double timestamp, double transportAgeMs, double captureLatencyMs,
                          double targetingLatencyMs, long nowNs) {
        if (!Double.isFinite(timestamp) || timestamp <= 0
                || !validLatency(transportAgeMs) || !validLatency(captureLatencyMs)
                || !validLatency(targetingLatencyMs)) {
            return false;
        }

        double totalAgeMs = transportAgeMs + captureLatencyMs + targetingLatencyMs;
        if (totalAgeMs > MAX_AGE_MS || timestamp == cameraTimestamp) {
            return false;
        }

        cameraTimestamp = timestamp;
        initialAgeMs = totalAgeMs;
        receivedNs = nowNs;
        return true;
    }

    /** Age continues increasing for repeated camera frames, even with fresh HTTP receipts. */
    public double getAgeMs(long nowNs) {
        return initialAgeMs + Math.max(0, (nowNs - receivedNs) / 1_000_000.0);
    }

    public void reset() {
        cameraTimestamp = Double.NaN;
        initialAgeMs = Double.POSITIVE_INFINITY;
        receivedNs = 0;
    }

    private static boolean validLatency(double latencyMs) {
        return Double.isFinite(latencyMs) && latencyMs >= 0;
    }
}
