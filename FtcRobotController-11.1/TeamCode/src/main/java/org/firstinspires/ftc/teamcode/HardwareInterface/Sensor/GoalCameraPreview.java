package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

import java.util.List;

/**
 * Unconfirmed camera geometry for manual calibration only. Results never authorize a shot.
 * Range and bearing are measured from the turret pivot in its zero-angle frame, not field space.
 */
public final class GoalCameraPreview {
    private static final double METERS_PER_INCH = 0.0254;
    private static final double MAX_SEPARATION_IN = 4.0;
    private static final double MAX_ROW_AXIS_VERTICAL_FRACTION = 0.20;

    private GoalCameraPreview() {}

    /** Tag pose in camera right/down/forward metres, with yaw/pitch/roll in radians. */
    public static final class Target {
        public final int id;
        public final double x, y, z, yaw, pitch, roll;

        public Target(int id, double x, double y, double z, double yaw, double pitch, double roll) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.z = z;
            this.yaw = yaw;
            this.pitch = pitch;
            this.roll = roll;
        }
    }

    public static final class Result {
        public final boolean valid;
        public final String status;
        public final int tagsUsed;
        public final double horizontalRangeIn, openingHeightIn, bearingDeg, maxSeparationIn;
        /** Fitted physical row centre from 3+ tags; manual movement diagnostic, never a shot target. */
        public final boolean rowReferenceValid;
        public final double rowBearingDeg;
        /** Direction of increasing tag IDs in turret-relative forward/left axes, or NaN. */
        public final double rowAxisDeg;

        private Result(boolean valid, String status, int tagsUsed, double horizontalRangeIn,
                       double openingHeightIn, double bearingDeg, double maxSeparationIn,
                       boolean rowReferenceValid, double rowBearingDeg, double rowAxisDeg) {
            this.valid = valid;
            this.status = status;
            this.tagsUsed = tagsUsed;
            this.horizontalRangeIn = horizontalRangeIn;
            this.openingHeightIn = openingHeightIn;
            this.bearingDeg = bearingDeg;
            this.maxSeparationIn = maxSeparationIn;
            this.rowReferenceValid = rowReferenceValid;
            this.rowBearingDeg = rowBearingDeg;
            this.rowAxisDeg = rowAxisDeg;
        }

        public static Result unavailable(String status) {
            return new Result(false, status, 0, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    false, Double.NaN, Double.NaN);
        }
    }

    /** Pure preview calculation; it neither checks nor changes mounting confirmation. */
    public static Result evaluate(GoalCameraCalibration.Mount mount, int firstTagId,
                                  List<Target> targets) {
        return evaluate(mount, firstTagId, targets, false);
    }

    /** Optionally requires the official upward-CELL orientation before deriving opening positions. */
    public static Result evaluate(GoalCameraCalibration.Mount mount, int firstTagId,
                                  List<Target> targets, boolean requireUpwardCellPose) {
        if (mount == null || !mount.isValid()) return Result.unavailable("Invalid camera mounting values");
        if (!GoalVisionCalibration.isGoalTag(firstTagId, firstTagId)) {
            return Result.unavailable("Invalid selected goal cluster");
        }
        if (targets == null) return Result.unavailable("No 3D tags from selected goal");
        double[][] openings = new double[4][];
        double[][] centers = new double[4][];
        int count = 0;
        for (Target target : targets) {
            if (target == null || !GoalVisionCalibration.isGoalTag(target.id, firstTagId)
                    || !Double.isFinite(target.x) || !Double.isFinite(target.y)
                    || !Double.isFinite(target.z) || target.z <= 0) continue;
            int index = target.id - firstTagId;
            if (centers[index] == null) centers[index] = new double[]{target.x, target.y, target.z};
            // Camera translation remains useful when the tag's ambiguous Euler pose cannot
            // establish the opening. Keep this diagnostic separate from opening validity.
            if (!Double.isFinite(target.yaw) || !Double.isFinite(target.pitch)
                    || !Double.isFinite(target.roll)) continue;
            if (requireUpwardCellPose && !GoalVisionCalibration.isUpwardCellPose(
                    mount, target.yaw, target.pitch, target.roll)) continue;
            if (openings[index] != null) continue;
            double[] opening = GoalVisionCalibration.openingInCamera(target.id,
                    target.x, target.y, target.z, target.yaw, target.pitch, target.roll);
            double rangeIn = Math.sqrt(opening[0] * opening[0] + opening[1] * opening[1]
                    + opening[2] * opening[2]) / METERS_PER_INCH;
            double heightIn = mount.openingInRobot(opening, 0)[2];
            if (!Double.isFinite(rangeIn) || !Double.isFinite(heightIn)
                    || rangeIn < 10.0
                    || rangeIn > GoalVisionCalibration.FIELD_SIZE_INCHES * Math.sqrt(2)
                    || heightIn <= 0 || heightIn > 80) continue;
            openings[index] = opening;
            count++;
        }
        RowReference row = fitRow(mount, firstTagId, centers);
        if (count == 0) return new Result(false, "No valid 3D tags from selected goal", 0,
                Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.isFinite(row.bearingDeg), row.bearingDeg, row.axisDeg);
        double[] mean = new double[3];
        for (double[] opening : openings) {
            if (opening == null) continue;
            for (int axis = 0; axis < 3; axis++) mean[axis] += opening[axis] / count;
        }
        double maxSeparation = 0;
        for (double[] opening : openings) {
            if (opening == null) continue;
            double separation = Math.sqrt(Math.pow(opening[0] - mean[0], 2)
                    + Math.pow(opening[1] - mean[1], 2)
                    + Math.pow(opening[2] - mean[2], 2)) / METERS_PER_INCH;
            maxSeparation = Math.max(maxSeparation, separation);
        }
        double[] transformed = mount.openingInRobot(mean, 0);
        double forward = transformed[0] - mount.pivotForwardIn;
        double left = transformed[1] - mount.pivotLeftIn;
        double rangeIn = Math.hypot(forward, left);
        double bearingDeg = Math.toDegrees(Math.atan2(left, forward));
        boolean valid = maxSeparation <= MAX_SEPARATION_IN
                && Double.isFinite(rangeIn) && rangeIn > 0
                && Double.isFinite(transformed[2]) && Double.isFinite(bearingDeg);
        return new Result(valid, valid ? "Unconfirmed preview only; no shot permission"
                : "Selected goal tag poses disagree", count, rangeIn, transformed[2],
                bearingDeg, maxSeparation, Double.isFinite(row.bearingDeg), row.bearingDeg, row.axisDeg);
    }

    private static RowReference fitRow(GoalCameraCalibration.Mount mount, int firstTagId,
                                       double[][] centers) {
        double[] mean = new double[3];
        double meanX = 0;
        double minimumX = Double.POSITIVE_INFINITY;
        double maximumX = Double.NEGATIVE_INFINITY;
        int count = 0;
        for (int index = 0; index < centers.length; index++) {
            double[] center = centers[index];
            if (center == null) continue;
            double x = GoalVisionCalibration.getTagLateralOffsetInches(firstTagId + index)
                    * METERS_PER_INCH;
            minimumX = Math.min(minimumX, x);
            maximumX = Math.max(maximumX, x);
            meanX += x;
            for (int axis = 0; axis < 3; axis++) mean[axis] += center[axis];
            count++;
        }
        if (count < 3 || maximumX - minimumX < 9.0 * METERS_PER_INCH) return RowReference.UNAVAILABLE;
        meanX /= count;
        for (int axis = 0; axis < 3; axis++) mean[axis] /= count;
        double variance = 0;
        double[] slope = new double[3];
        for (int index = 0; index < centers.length; index++) {
            if (centers[index] == null) continue;
            double x = GoalVisionCalibration.getTagLateralOffsetInches(firstTagId + index)
                    * METERS_PER_INCH - meanX;
            variance += x * x;
            for (int axis = 0; axis < 3; axis++) {
                slope[axis] += x * (centers[index][axis] - mean[axis]);
            }
        }
        for (int axis = 0; axis < 3; axis++) slope[axis] /= variance;
        double scale = Math.sqrt(slope[0] * slope[0] + slope[1] * slope[1] + slope[2] * slope[2]);
        if (!Double.isFinite(scale) || scale < 0.75 || scale > 1.25) return RowReference.UNAVAILABLE;
        // The intercept at known tag X=0 stays fixed even when one tag disappears.
        double[] rowCenter = new double[3];
        for (int axis = 0; axis < 3; axis++) rowCenter[axis] = mean[axis] - slope[axis] * meanX;
        for (int index = 0; index < centers.length; index++) {
            if (centers[index] == null) continue;
            double x = GoalVisionCalibration.getTagLateralOffsetInches(firstTagId + index)
                    * METERS_PER_INCH;
            double squaredError = 0;
            for (int axis = 0; axis < 3; axis++) {
                double error = centers[index][axis] - rowCenter[axis] - slope[axis] * x;
                squaredError += error * error;
            }
            if (!Double.isFinite(squaredError) || Math.sqrt(squaredError) > 0.020) {
                return RowReference.UNAVAILABLE;
            }
        }
        double[] transformed = mount.openingInRobot(rowCenter, 0);
        double forward = transformed[0] - mount.pivotForwardIn;
        double left = transformed[1] - mount.pivotLeftIn;
        double bearingDeg = Double.isFinite(forward) && Double.isFinite(left) && Math.hypot(forward, left) > 0
                ? Math.toDegrees(Math.atan2(left, forward)) : Double.NaN;
        double axisDeg = Double.NaN;
        double verticalFraction = Math.abs(mount.cameraVectorUp(slope[0], slope[1], slope[2])) / scale;
        if (Double.isFinite(verticalFraction) && verticalFraction <= MAX_ROW_AXIS_VERTICAL_FRACTION) {
            double[] transformedEnd = mount.openingInRobot(new double[]{
                    rowCenter[0] + slope[0], rowCenter[1] + slope[1], rowCenter[2] + slope[2]}, 0);
            double axisForward = transformedEnd[0] - transformed[0];
            double axisLeft = transformedEnd[1] - transformed[1];
            if (Double.isFinite(axisForward) && Double.isFinite(axisLeft) && Math.hypot(axisForward, axisLeft) > 0) {
                axisDeg = Math.toDegrees(Math.atan2(axisLeft, axisForward));
            }
        }
        return new RowReference(bearingDeg, axisDeg);
    }

    private static final class RowReference {
        private static final RowReference UNAVAILABLE = new RowReference(Double.NaN, Double.NaN);
        final double bearingDeg;
        final double axisDeg;

        RowReference(double bearingDeg, double axisDeg) {
            this.bearingDeg = bearingDeg;
            this.axisDeg = axisDeg;
        }
    }
}
