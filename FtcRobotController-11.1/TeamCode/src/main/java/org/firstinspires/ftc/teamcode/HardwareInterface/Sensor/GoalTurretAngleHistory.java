package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Camera-time physical turret angle. Unknown samples prevent interpolation across a sweep. */
public final class GoalTurretAngleHistory {
    private static final int CAPACITY = 256;
    private static final long MAX_GAP_NS = 50_000_000L;
    private static final long MAX_CAPTURE_AGE_NS = 150_000_000L;
    private final long[] times = new long[CAPACITY];
    private final double[] angles = new double[CAPACITY];
    private int start;
    private int count;

    public synchronized void record(long timestampNs, double physicalAngleRad) {
        if (count > 0 && timestampNs < times[index(count - 1)]) return;
        double angle = Double.isFinite(physicalAngleRad) ? physicalAngleRad : Double.NaN;
        if (count > 0 && timestampNs == times[index(count - 1)]) {
            angles[index(count - 1)] = angle;
            return;
        }
        int next;
        if (count == CAPACITY) {
            next = start;
            start = (start + 1) % CAPACITY;
        } else {
            next = index(count++);
        }
        times[next] = timestampNs;
        angles[next] = angle;
    }

    public synchronized double angleAt(long captureNs, long nowNs) {
        if (count == 0 || captureNs > nowNs || nowNs - captureNs > MAX_CAPTURE_AGE_NS
                || nowNs < times[index(count - 1)] || nowNs - times[index(count - 1)] > MAX_GAP_NS
                || captureNs < times[start] || captureNs > times[index(count - 1)]) return Double.NaN;
        for (int offset = 0; offset < count; offset++) {
            int after = index(offset);
            if (times[after] == captureNs) return angles[after];
            if (times[after] > captureNs) {
                int before = index(offset - 1);
                if (times[after] - times[before] > MAX_GAP_NS
                        || !Double.isFinite(angles[before]) || !Double.isFinite(angles[after])) return Double.NaN;
                double fraction = (captureNs - times[before]) / (double) (times[after] - times[before]);
                double change = Math.atan2(Math.sin(angles[after] - angles[before]),
                        Math.cos(angles[after] - angles[before]));
                return angles[before] + fraction * change;
            }
        }
        return Double.NaN;
    }

    public synchronized void reset() {
        start = 0;
        count = 0;
    }

    private int index(int offset) {
        return (start + offset) % CAPACITY;
    }
}
