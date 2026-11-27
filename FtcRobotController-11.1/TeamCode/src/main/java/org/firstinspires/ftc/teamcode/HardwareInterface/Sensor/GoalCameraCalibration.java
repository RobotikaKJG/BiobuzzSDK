package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Measured camera mounting for automatic shooting. Distances are inches, angles degrees. */
public final class GoalCameraCalibration {
    public static volatile boolean cameraOnTurret = true;
    public static volatile boolean mountingConfirmed = false;
    // The lens looks along the shooter's horizontal bearing and is above the turret axis.
    public static volatile double cameraYawAtTurretZeroDeg = 0.0;
    public static volatile double cameraForwardFromPivotIn = 0.0;
    public static volatile double cameraLeftFromPivotIn = 0.0;
    // Exact STEP geometry + current Pinpoint pod offsets; see docs/robot-cad-measurements.json.
    // Robot forward is CAD -Y, robot left is CAD +X. Units below are inches.
    public static volatile double pivotForwardIn = -2.784 / 25.4;
    public static volatile double pivotLeftIn = 0.100 / 25.4;
    // Phone-level measurement on 2026-11-16; replaces the earlier approximate 30-degree value.
    public static volatile double cameraUpwardPitchDeg = 45.0;
    // Clockwise rotation about the viewing axis, seen looking forward from the camera.
    // Kept at zero until independently checked; the diagnostic pan fit suggests about +2 degrees.
    public static volatile double cameraClockwiseRollDeg = 0.0;
    // Lens optical center above the floor, measured on the current turret mount.
    public static volatile double cameraHeightIn = 26.0 / 2.54;

    private GoalCameraCalibration() {}

    /** A complete immutable measurement set, or null until the mount is confirmed. */
    public static Mount getConfirmedMount() {
        if (!mountingConfirmed) return null;
        return getNumericalMount();
    }

    /**
     * Numerically valid mounting snapshot for diagnostic previews, even before physical verification.
     * This does not confirm the mount or permit automatic aiming or feeding.
     */
    public static Mount getNumericalMount() {
        Mount mount = new Mount(cameraOnTurret, cameraYawAtTurretZeroDeg,
                cameraForwardFromPivotIn, cameraLeftFromPivotIn, pivotForwardIn,
                pivotLeftIn, cameraUpwardPitchDeg, cameraClockwiseRollDeg, cameraHeightIn);
        return mount.isValid() ? mount : null;
    }

    public static final class Mount {
        public final boolean cameraOnTurret;
        public final double yawDeg, forwardIn, leftIn, pivotForwardIn, pivotLeftIn, pitchDeg, rollDeg, heightIn;

        public Mount(boolean cameraOnTurret, double yawDeg, double forwardIn, double leftIn,
                     double pivotForwardIn, double pivotLeftIn, double pitchDeg, double heightIn) {
            this(cameraOnTurret, yawDeg, forwardIn, leftIn, pivotForwardIn, pivotLeftIn,
                    pitchDeg, 0.0, heightIn);
        }

        public Mount(boolean cameraOnTurret, double yawDeg, double forwardIn, double leftIn,
                     double pivotForwardIn, double pivotLeftIn, double pitchDeg,
                     double rollDeg, double heightIn) {
            this.cameraOnTurret = cameraOnTurret;
            this.yawDeg = yawDeg;
            this.forwardIn = forwardIn;
            this.leftIn = leftIn;
            this.pivotForwardIn = pivotForwardIn;
            this.pivotLeftIn = pivotLeftIn;
            this.pitchDeg = pitchDeg;
            this.rollDeg = rollDeg;
            this.heightIn = heightIn;
        }

        public boolean isValid() {
            return Double.isFinite(yawDeg) && Double.isFinite(forwardIn) && Double.isFinite(leftIn)
                    && Double.isFinite(pivotForwardIn) && Double.isFinite(pivotLeftIn)
                    && Double.isFinite(pitchDeg) && Math.abs(pitchDeg) < 90
                    && Double.isFinite(rollDeg)
                    && Double.isFinite(heightIn) && heightIn > 0;
        }

        public boolean sameAs(Mount other) {
            return other != null && cameraOnTurret == other.cameraOnTurret
                    && yawDeg == other.yawDeg && forwardIn == other.forwardIn && leftIn == other.leftIn
                    && pivotForwardIn == other.pivotForwardIn && pivotLeftIn == other.pivotLeftIn
                    && pitchDeg == other.pitchDeg && rollDeg == other.rollDeg && heightIn == other.heightIn;
        }

        /** Camera right/down/forward metres -> robot forward/left/absolute-height inches. */
        public double[] openingInRobot(double[] openingMeters, double turretAngleRad) {
            if (!isValid() || openingMeters == null || openingMeters.length < 3
                    || !Double.isFinite(openingMeters[0]) || !Double.isFinite(openingMeters[1])
                    || !Double.isFinite(openingMeters[2])
                    || (cameraOnTurret && !Double.isFinite(turretAngleRad))) {
                return new double[]{Double.NaN, Double.NaN, Double.NaN};
            }
            double turret = cameraOnTurret ? turretAngleRad : 0;
            double yaw = turret + Math.toRadians(yawDeg);
            double pitch = Math.toRadians(pitchDeg);
            double roll = Math.toRadians(rollDeg);
            double right = openingMeters[0] * Math.cos(roll) - openingMeters[1] * Math.sin(roll);
            double down = openingMeters[0] * Math.sin(roll) + openingMeters[1] * Math.cos(roll);
            double forward = (openingMeters[2] * Math.cos(pitch)
                    + down * Math.sin(pitch)) / 0.0254;
            double left = -right / 0.0254;
            double cameraForward = pivotForwardIn + forwardIn * Math.cos(turret) - leftIn * Math.sin(turret);
            double cameraLeft = pivotLeftIn + forwardIn * Math.sin(turret) + leftIn * Math.cos(turret);
            return new double[]{cameraForward + forward * Math.cos(yaw) - left * Math.sin(yaw),
                    cameraLeft + forward * Math.sin(yaw) + left * Math.cos(yaw),
                    openingHeightInches(openingMeters)};
        }

        public double openingHeightInches(double[] openingMeters) {
            return heightIn + cameraVectorUp(openingMeters[0], openingMeters[1], openingMeters[2]) / 0.0254;
        }

        /** Upward component of a camera vector on a level chassis; input units are retained. */
        public double cameraVectorUp(double x, double y, double z) {
            double pitch = Math.toRadians(pitchDeg);
            double roll = Math.toRadians(rollDeg);
            double down = x * Math.sin(roll) + y * Math.cos(roll);
            return z * Math.sin(pitch) - down * Math.cos(pitch);
        }
    }
}
