package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Geometry for the moving red and blue BIOBUZZ clusters, independent of a static field map. */
public final class GoalVisionCalibration {
    public static final int FIRST_TAG_ID = 30;
    public static final int AUDIENCE_FIRST_TAG_ID = 34;
    public static final int BLUE_AUDIENCE_FIRST_TAG_ID = 38;
    public static final int BLUE_FIRST_TAG_ID = 42;
    public static final int LAST_TAG_ID = 45;
    public static final String TAG_RANGE_LABEL = "30-45";
    public static final double TAG_SIZE_INCHES = 3.25;
    public static final double CAMERA_HEIGHT_MM = 180;
    public static final double CAMERA_OFFSET_ALONG_VIEW_MM = 100;
    public static final double CAMERA_UPWARD_PITCH_DEG = 26;
    // Fixed physical camera direction relative to the robot's Pedro forward axis.
    // Turret zero is robot-forward; the chassis camera faces 180 degrees away.
    // Keep this mounting calibration independent of changes to the aiming trim.
    public static final double CAMERA_YAW_IN_LOCALIZER_FRAME_DEG = 180;
    public static final double FIELD_SIZE_INCHES = 141.5;

    // FIRST Vision SDK 12.0 AprilTagGameDatabase.getBioBuzzCluster(), in inches.
    // These offsets describe tag centers relative to the CELL opening center.
    // The opening moves when the HIVE tips and cannot serve as a fixed field landmark.
    private static final double[] TAG_X = {-6.5, -2.75, 2.75, 6.5};
    private static final double TAG_Y = 7.1874;
    private static final double TAG_Z = -5.622;
    private static final double METERS_PER_INCH = 0.0254;
    private static final double MIN_ROW_BASELINE_INCHES = 9.0;
    private static final double MIN_ROW_HORIZONTAL_SCALE = 0.75;
    private static final double MAX_ROW_HORIZONTAL_SCALE = 1.25;
    private static final double MAX_ROW_VERTICAL_COMPONENT = 0.20;
    private static final double MAX_ROW_FIT_ERROR_METERS = 0.020;
    // Official BIOBUZZ manual sections 9.6/9.9: the scorable CELL floor is tilted 30 degrees.
    // Allow 10 degrees for physical/setup and pose error, while rejecting the opposite pose branch.
    private static final double CELL_FLOOR_TILT_DEG = 30.0;
    private static final double CELL_POSE_TOLERANCE_DEG = 10.0;

    private GoalVisionCalibration() {}

    public static boolean isGoalTag(int id) {
        return id >= FIRST_TAG_ID && id <= LAST_TAG_ID;
    }

    /** Tag-centre lateral position within its cluster, for translation-only row fitting. */
    static double getTagLateralOffsetInches(int id) {
        if (!isGoalTag(id)) throw new IllegalArgumentException("Expected tag " + TAG_RANGE_LABEL);
        return TAG_X[(id - FIRST_TAG_ID) % TAG_X.length];
    }

    public static boolean isGoalTag(int id, int firstTagId) {
        return isGoalTag(firstTagId) && (firstTagId - FIRST_TAG_ID) % TAG_X.length == 0
                && id >= firstTagId && id < firstTagId + TAG_X.length;
    }

    /**
     * Returns the CELL opening center in camera coordinates (right, down, forward), metres.
     * Applying the measured tag rotation accounts for changes in CELL orientation.
     */
    public static double[] openingInCamera(int id, double x, double y, double z,
                                        double yaw, double pitch, double roll) {
        if (!isGoalTag(id)) throw new IllegalArgumentException("Expected tag " + TAG_RANGE_LABEL);
        // Every official cluster uses ascending IDs in its own tag frame.
        // The measured rotation handles their different orientations on the field.
        int memberIndex = (id - FIRST_TAG_ID) % TAG_X.length;
        double[] offset = rotate(-TAG_X[memberIndex] * METERS_PER_INCH,
                -TAG_Y * METERS_PER_INCH, -TAG_Z * METERS_PER_INCH, yaw, pitch, roll);
        return new double[]{x + offset[0], y + offset[1], z + offset[2]};
    }

    /**
     * Physical orientation prior for a scorable upward CELL, using calibrated camera axes.
     * Tag X follows its horizontal row; tag Y slopes down into the CELL and tag Z points up.
     * A plausible normal alone is insufficient: the signed tag-Y check rejects a downward CELL.
     */
    public static boolean isUpwardCellPose(GoalCameraCalibration.Mount mount,
                                           double yaw, double pitch, double roll) {
        if (mount == null || !mount.isValid() || !Double.isFinite(yaw)
                || !Double.isFinite(pitch) || !Double.isFinite(roll)) return false;
        double[] x = rotate(1, 0, 0, yaw, pitch, roll);
        double[] y = rotate(0, 1, 0, yaw, pitch, roll);
        double[] z = rotate(0, 0, 1, yaw, pitch, roll);
        double xUp = mount.cameraVectorUp(x[0], x[1], x[2]);
        double yUp = mount.cameraVectorUp(y[0], y[1], y[2]);
        double zUp = mount.cameraVectorUp(z[0], z[1], z[2]);
        double minimumTilt = Math.toRadians(CELL_FLOOR_TILT_DEG - CELL_POSE_TOLERANCE_DEG);
        double maximumTilt = Math.toRadians(CELL_FLOOR_TILT_DEG + CELL_POSE_TOLERANCE_DEG);
        double tolerance = Math.toRadians(CELL_POSE_TOLERANCE_DEG);
        double rounding = 1e-9;
        return Double.isFinite(xUp) && Double.isFinite(yUp) && Double.isFinite(zUp)
                && Math.abs(xUp) <= Math.sin(tolerance) + rounding
                && zUp >= Math.cos(maximumTilt) - rounding
                && zUp <= Math.cos(minimumTilt) + rounding
                && yUp >= -Math.sin(maximumTilt) - rounding
                && yUp <= -Math.sin(minimumTilt) + rounding;
    }

    /** Camera-space opening -> robot-center (forward, left), in inches. */
    public static double[] openingInRobot(double[] opening) {
        double[] robotVector = cameraVectorInRobot(opening[0], opening[1], opening[2]);
        double cameraYaw = Math.toRadians(CAMERA_YAW_IN_LOCALIZER_FRAME_DEG);
        double cameraOffset = CAMERA_OFFSET_ALONG_VIEW_MM / 1000.0;
        return new double[]{
                (robotVector[0] + cameraOffset * Math.cos(cameraYaw)) / METERS_PER_INCH,
                (robotVector[1] + cameraOffset * Math.sin(cameraYaw)) / METERS_PER_INCH};
    }

    public static double openingHeightInches(double[] opening) {
        double tilt = Math.toRadians(CAMERA_UPWARD_PITCH_DEG);
        return (CAMERA_HEIGHT_MM / 1000.0 + opening[2] * Math.sin(tilt)
                - opening[1] * Math.cos(tilt)) / METERS_PER_INCH;
    }

    /**
     * Uses the tag row's field-X direction to estimate heading closest to the odometry heading.
     * The HIVE tips around an axis parallel to this row, preserving its horizontal direction.
     * The row gives heading modulo 180 degrees, so the reference selects the nearest solution.
     * Positions are in camera metres and indexed by tag ID minus the active cluster's first ID.
     */
    public static double rowHeadingRadians(double[][] tagPositionsMeters, double referenceHeading) {
        if (tagPositionsMeters == null || tagPositionsMeters.length < TAG_X.length
                || !Double.isFinite(referenceHeading)) return Double.NaN;

        int count = 0;
        double meanTagX = 0;
        double[] meanPosition = new double[3];
        double minTagX = Double.POSITIVE_INFINITY;
        double maxTagX = Double.NEGATIVE_INFINITY;
        for (int index = 0; index < TAG_X.length; index++) {
            double[] position = tagPositionsMeters[index];
            if (position == null) continue;
            if (position.length < 3 || !Double.isFinite(position[0])
                    || !Double.isFinite(position[1]) || !Double.isFinite(position[2])) {
                return Double.NaN;
            }
            double tagX = TAG_X[index] * METERS_PER_INCH;
            meanTagX += tagX;
            for (int axis = 0; axis < 3; axis++) meanPosition[axis] += position[axis];
            minTagX = Math.min(minTagX, tagX);
            maxTagX = Math.max(maxTagX, tagX);
            count++;
        }
        if (count < 2 || maxTagX - minTagX < MIN_ROW_BASELINE_INCHES * METERS_PER_INCH) {
            return Double.NaN;
        }
        meanTagX /= count;
        for (int axis = 0; axis < 3; axis++) meanPosition[axis] /= count;

        double variance = 0;
        double[] rowDirection = new double[3];
        for (int index = 0; index < TAG_X.length; index++) {
            double[] position = tagPositionsMeters[index];
            if (position == null) continue;
            double centeredTagX = TAG_X[index] * METERS_PER_INCH - meanTagX;
            variance += centeredTagX * centeredTagX;
            for (int axis = 0; axis < 3; axis++) {
                rowDirection[axis] += centeredTagX * (position[axis] - meanPosition[axis]);
            }
        }
        for (int axis = 0; axis < 3; axis++) rowDirection[axis] /= variance;

        double squaredError = 0;
        for (int index = 0; index < TAG_X.length; index++) {
            double[] position = tagPositionsMeters[index];
            if (position == null) continue;
            double centeredTagX = TAG_X[index] * METERS_PER_INCH - meanTagX;
            for (int axis = 0; axis < 3; axis++) {
                double residual = position[axis] - meanPosition[axis]
                        - centeredTagX * rowDirection[axis];
                squaredError += residual * residual;
            }
        }
        if (Math.sqrt(squaredError / count) > MAX_ROW_FIT_ERROR_METERS) return Double.NaN;

        double[] robotDirection = cameraVectorInRobot(rowDirection[0], rowDirection[1], rowDirection[2]);
        double horizontalScale = Math.hypot(robotDirection[0], robotDirection[1]);
        if (horizontalScale < MIN_ROW_HORIZONTAL_SCALE || horizontalScale > MAX_ROW_HORIZONTAL_SCALE
                || Math.abs(robotDirection[2]) > MAX_ROW_VERTICAL_COMPONENT) {
            return Double.NaN;
        }
        double candidateHeading = -Math.atan2(robotDirection[1], robotDirection[0]);
        return referenceHeading + Math.IEEEremainder(candidateHeading - referenceHeading, Math.PI);
    }

    private static double[] cameraVectorInRobot(double x, double y, double z) {
        double tilt = Math.toRadians(CAMERA_UPWARD_PITCH_DEG);
        double forward = z * Math.cos(tilt) + y * Math.sin(tilt);
        double left = -x;
        double up = z * Math.sin(tilt) - y * Math.cos(tilt);
        double yaw = Math.toRadians(CAMERA_YAW_IN_LOCALIZER_FRAME_DEG);
        return new double[]{forward * Math.cos(yaw) - left * Math.sin(yaw),
                forward * Math.sin(yaw) + left * Math.cos(yaw), up};
    }

    private static double[] rotate(double x, double y, double z,
                                   double yaw, double pitch, double roll) {
        // Tag-to-camera rotation Rz(yaw) Ry(pitch) Rx(roll), radians.
        double y1 = Math.cos(roll) * y - Math.sin(roll) * z;
        double z1 = Math.sin(roll) * y + Math.cos(roll) * z;
        double x2 = Math.cos(pitch) * x + Math.sin(pitch) * z1;
        double z2 = -Math.sin(pitch) * x + Math.cos(pitch) * z1;
        return new double[]{Math.cos(yaw) * x2 - Math.sin(yaw) * y1,
                Math.sin(yaw) * x2 + Math.cos(yaw) * y1, z2};
    }
}
