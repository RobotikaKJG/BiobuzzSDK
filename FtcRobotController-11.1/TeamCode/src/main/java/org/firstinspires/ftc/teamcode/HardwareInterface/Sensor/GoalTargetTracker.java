package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Tracks the observed opening using camera-time odometry without changing robot localization. */
public final class GoalTargetTracker {
    private static final int HISTORY_CAPACITY = 256;
    private static final long MAX_CAPTURE_AGE_NS = 150_000_000L;
    private static final long MAX_POSE_GAP_NS = 500_000_000L;
    private static final long MAX_OBSERVATION_GAP_NS = 300_000_000L;
    private static final double CONSISTENCY_INCHES = 4.0;
    private static final double LARGE_JUMP_INCHES = 12.0;
    private static final double UPDATE_WEIGHT = 0.5;

    private final long[] poseTimes = new long[HISTORY_CAPACITY];
    private final double[] poseX = new double[HISTORY_CAPACITY];
    private final double[] poseY = new double[HISTORY_CAPACITY];
    private final double[] poseHeading = new double[HISTORY_CAPACITY];
    private int historyStart;
    private int historyCount;

    private final double[] pendingX = new double[3];
    private final double[] pendingY = new double[3];
    private int pendingCount;
    private int pendingRequired;
    private long pendingCaptureNs;
    private long lastObservationCaptureNs;
    private boolean hasObservationTimestamp;
    private long observationBoundaryNs;
    private boolean hasObservationBoundary;
    private boolean refreshRequested;
    private boolean refreshFinished;

    private volatile Target target;

    public GoalTargetTracker(double goalX, double goalY) {
        if (!Double.isFinite(goalX) || !Double.isFinite(goalY)) {
            throw new IllegalArgumentException("Goal coordinates must be finite");
        }
        target = new Target(goalX, goalY, TargetSource.FIELD_COORDINATES);
    }

    /** Records odometry in inches and radians. A long gap starts a new history segment. */
    public synchronized void recordPose(long nowNs, double x, double y, double heading) {
        if (!validPose(x, y, heading)) return;
        if (historyCount > 0) {
            int latest = historyIndex(historyCount - 1);
            if (nowNs < poseTimes[latest]) return;
            if (nowNs == poseTimes[latest]) {
                poseX[latest] = x;
                poseY[latest] = y;
                poseHeading[latest] = normalizeRadians(heading);
                return;
            }
            if (nowNs - poseTimes[latest] > MAX_POSE_GAP_NS) {
                historyStart = 0;
                historyCount = 0;
                pendingCount = 0;
            }
        }

        int index;
        if (historyCount == HISTORY_CAPACITY) {
            index = historyStart;
            historyStart = (historyStart + 1) % HISTORY_CAPACITY;
        } else {
            index = historyIndex(historyCount);
            historyCount++;
        }
        poseTimes[index] = nowNs;
        poseX[index] = x;
        poseY[index] = y;
        poseHeading[index] = normalizeRadians(heading);
    }

    /**
     * Uses a robot-center opening vector measured at capture time, in forward/left inches.
     * Returns true only when consecutive observations validate and publish a target update.
     */
    public synchronized boolean observe(long captureNs, double robotForwardIn,
                                        double robotLeftIn, long nowNs) {
        Target current = target;
        if (!Double.isFinite(robotForwardIn) || !Double.isFinite(robotLeftIn)
                || captureNs > nowNs || nowNs - captureNs > MAX_CAPTURE_AGE_NS
                || (current.source == TargetSource.MANUAL && !refreshRequested)
                || (hasObservationBoundary && captureNs <= observationBoundaryNs)
                || (hasObservationTimestamp && captureNs <= lastObservationCaptureNs)) {
            return false;
        }
        Pose capturePose = poseAt(captureNs);
        if (capturePose == null) return false;

        double cos = Math.cos(capturePose.heading);
        double sin = Math.sin(capturePose.heading);
        double observedX = capturePose.x + cos * robotForwardIn - sin * robotLeftIn;
        double observedY = capturePose.y + sin * robotForwardIn + cos * robotLeftIn;
        if (!Double.isFinite(observedX) || !Double.isFinite(observedY)) return false;

        lastObservationCaptureNs = captureNs;
        hasObservationTimestamp = true;
        int required = current.source != TargetSource.VISION
                || Math.hypot(observedX - current.x, observedY - current.y) > LARGE_JUMP_INCHES
                ? 3 : 2;
        if (pendingCount > 0 && (captureNs - pendingCaptureNs > MAX_OBSERVATION_GAP_NS
                || !consistentWithPending(observedX, observedY))) {
            pendingCount = 0;
        }
        if (pendingCount == 0) {
            pendingRequired = required;
        } else {
            pendingRequired = Math.max(pendingRequired, required);
        }
        pendingX[pendingCount] = observedX;
        pendingY[pendingCount] = observedY;
        pendingCount++;
        pendingCaptureNs = captureNs;
        if (pendingCount < pendingRequired) return false;

        double meanX = 0;
        double meanY = 0;
        for (int i = 0; i < pendingCount; i++) {
            meanX += pendingX[i] / pendingCount;
            meanY += pendingY[i] / pendingCount;
        }
        if (current.source == TargetSource.VISION && pendingRequired == 2) {
            meanX = current.x + UPDATE_WEIGHT * (meanX - current.x);
            meanY = current.y + UPDATE_WEIGHT * (meanY - current.y);
        }
        target = new Target(meanX, meanY, TargetSource.VISION);
        pendingCount = 0;
        if (refreshRequested) refreshFinished = true;
        return true;
    }

    public double getAngleDegrees(double x, double y, double heading) {
        if (!validPose(x, y, heading)) return Double.NaN;
        Target current = target;
        double dx = current.x - x;
        double dy = current.y - y;
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0 && dy == 0)) {
            return Double.NaN;
        }
        return Math.toDegrees(normalizeRadians(Math.atan2(dy, dx) - heading));
    }

    public double getDistance(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return Double.NaN;
        Target current = target;
        double distance = Math.hypot(current.x - x, current.y - y);
        return Double.isFinite(distance) ? distance : Double.NaN;
    }

    /** Both coordinates come from the same immutable target publication. */
    public TargetPosition getTargetPosition() {
        Target current = target;
        return new TargetPosition(current.x, current.y);
    }

    public static final class TargetPosition {
        public final double xIn;
        public final double yIn;

        private TargetPosition(double xIn, double yIn) {
            this.xIn = xIn;
            this.yIn = yIn;
        }
    }

    /** Selects a different goal while retaining camera-time pose history for new observations. */
    public synchronized boolean selectGoal(long nowNs, double goalX, double goalY) {
        if (!Double.isFinite(goalX) || !Double.isFinite(goalY)) return false;
        pendingCount = 0;
        observationBoundaryNs = nowNs;
        hasObservationBoundary = true;
        refreshRequested = false;
        refreshFinished = false;
        target = new Target(goalX, goalY, TargetSource.FIELD_COORDINATES);
        return true;
    }

    /** Uses the operator's centered-turret alignment while retaining the estimated goal range. */
    public boolean calibrateForward(long nowNs, double x, double y, double heading) {
        return calibrateAim(nowNs, x, y, heading, 0.0);
    }

    /** Saves the operator's turret alignment, with the turret angle in robot-relative radians. */
    public synchronized boolean calibrateAim(long nowNs, double x, double y, double heading,
                                            double turretAngleRadians) {
        if (!validPose(x, y, heading) || !Double.isFinite(turretAngleRadians)) return false;
        Target current = target;
        double distance = Math.hypot(current.x - x, current.y - y);
        if (!Double.isFinite(distance) || distance <= 0) return false;
        double aimHeading = normalizeRadians(heading) + normalizeRadians(turretAngleRadians);
        double goalX = x + distance * Math.cos(aimHeading);
        double goalY = y + distance * Math.sin(aimHeading);
        if (!Double.isFinite(goalX) || !Double.isFinite(goalY)) return false;

        pendingCount = 0;
        observationBoundaryNs = nowNs;
        hasObservationBoundary = true;
        refreshRequested = false;
        refreshFinished = false;
        target = new Target(goalX, goalY, TargetSource.MANUAL);
        return true;
    }

    /** Keeps the same physical target when an explicit reset changes the pose coordinate frame. */
    public synchronized void rebase(double oldX, double oldY, double oldHeading,
                                    double newX, double newY, double newHeading) {
        if (!validPose(oldX, oldY, oldHeading) || !validPose(newX, newY, newHeading)) return;
        double rotation = normalizeRadians(newHeading - oldHeading);
        double cos = Math.cos(rotation);
        double sin = Math.sin(rotation);
        for (int i = 0; i < historyCount; i++) {
            int index = historyIndex(i);
            double dx = poseX[index] - oldX;
            double dy = poseY[index] - oldY;
            poseX[index] = newX + cos * dx - sin * dy;
            poseY[index] = newY + sin * dx + cos * dy;
            poseHeading[index] = normalizeRadians(poseHeading[index] + rotation);
        }
        for (int i = 0; i < pendingCount; i++) {
            double dx = pendingX[i] - oldX;
            double dy = pendingY[i] - oldY;
            pendingX[i] = newX + cos * dx - sin * dy;
            pendingY[i] = newY + sin * dx + cos * dy;
        }
        Target current = target;
        double dx = current.x - oldX;
        double dy = current.y - oldY;
        target = new Target(newX + cos * dx - sin * dy,
                newY + sin * dx + cos * dy, current.source);
    }

    public boolean hasVisionTarget() {
        return target.source == TargetSource.VISION;
    }

    public boolean hasManualReference() {
        return target.source == TargetSource.MANUAL;
    }

    /** Requests another validated observation while preserving the current aiming target. */
    public synchronized void requestRefresh() {
        if (!refreshRequested) {
            if (target.source == TargetSource.MANUAL) pendingCount = 0;
            refreshRequested = true;
            refreshFinished = false;
        }
    }

    public synchronized boolean consumeRefreshFinished() {
        if (!refreshFinished) return false;
        refreshRequested = false;
        refreshFinished = false;
        return true;
    }

    public synchronized void cancelRefresh() {
        refreshRequested = false;
        refreshFinished = false;
        if (target.source == TargetSource.MANUAL) pendingCount = 0;
    }

    public synchronized boolean hasPoseAt(long timestampNs) {
        return historyCount > 0 && timestampNs >= poseTimes[historyStart]
                && timestampNs <= poseTimes[historyIndex(historyCount - 1)];
    }

    public synchronized double getHeadingAt(long timestampNs) {
        Pose pose = poseAt(timestampNs);
        return pose == null ? Double.NaN : pose.heading;
    }

    private boolean consistentWithPending(double x, double y) {
        for (int i = 0; i < pendingCount; i++) {
            if (Math.hypot(x - pendingX[i], y - pendingY[i]) > CONSISTENCY_INCHES) return false;
        }
        return true;
    }

    private Pose poseAt(long timestampNs) {
        if (!hasPoseAt(timestampNs)) return null;
        int low = 0;
        int high = historyCount - 1;
        while (low <= high) {
            int middle = (low + high) / 2;
            int index = historyIndex(middle);
            if (poseTimes[index] == timestampNs) {
                return new Pose(poseX[index], poseY[index], poseHeading[index]);
            }
            if (poseTimes[index] < timestampNs) low = middle + 1;
            else high = middle - 1;
        }
        int before = historyIndex(high);
        int after = historyIndex(low);
        double fraction = (timestampNs - poseTimes[before])
                / (double) (poseTimes[after] - poseTimes[before]);
        double headingChange = normalizeRadians(poseHeading[after] - poseHeading[before]);
        return new Pose(poseX[before] + fraction * (poseX[after] - poseX[before]),
                poseY[before] + fraction * (poseY[after] - poseY[before]),
                normalizeRadians(poseHeading[before] + fraction * headingChange));
    }

    private int historyIndex(int offset) {
        return (historyStart + offset) % HISTORY_CAPACITY;
    }

    private static boolean validPose(double x, double y, double heading) {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
    }

    private static double normalizeRadians(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private enum TargetSource { FIELD_COORDINATES, VISION, MANUAL }

    private static final class Target {
        final double x;
        final double y;
        final TargetSource source;

        Target(double x, double y, TargetSource source) {
            this.x = x;
            this.y = y;
            this.source = source;
        }
    }

    private static final class Pose {
        final double x;
        final double y;
        final double heading;

        Pose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }
}
