package org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot;

/**
 * Measured calibration for the fixed-elevation launcher. Distances are inches,
 * angles are radians unless a name says degrees, and times are seconds.
 *
 * <p>Automatic feeding stays disabled until calibrationConfirmed is true and
 * all required measurements are valid. Reported samples can be recorded before
 * their measurement references are confirmed; missing values stay NaN.</p>
 */
public final class AutomaticShootConfig {
    private AutomaticShootConfig() {}

    public static volatile boolean calibrationConfirmed = false;
    public static volatile boolean motionAllowed = false;

    /** First reported successful shot: 90 cm horizontally from ball release to goal opening. */
    public static volatile double[] distanceInches = {90.0 / 2.54};
    /** Confirmed shooter setting for the timed 90 cm clips. */
    public static volatile double[] rpm = {3170.0};
    /** Provisional median for the three retained shots in IMG_6362.mov; see docs/shot-video-review.md. */
    public static volatile double[] flightTimeSec = {0.52};

    /** Reported goal height; verify the SDK aim-point reference before confirming calibration.
     * The official high opening lower edge is about 135.9 cm, close to the reported 135 cm. */
    public static volatile double calibrationGoalHeightInches = 135.0 / 2.54;
    /** Fixed ball-center release height for this empirical table; not the camera lens height. */
    public static volatile double calibrationReleaseHeightInches = 31.0 / 2.54;
    public static volatile double goalHeightToleranceInches = 1.0;

    /**
     * Effective turret/flywheel command-to-response prediction horizon, measured
     * while continuously tracking. Zero means an instantaneous current-state
     * solution. This is not feeder transit time; using feed-to-exit time here
     * would repeatedly predict ahead of a ball that is already in transit.
     * Leave NaN until the continuous command response has been measured.
     */
    public static volatile double commandLatencySec = Double.NaN;

    /**
     * Release/pivot offset from the localizer origin, forward and left.
     * The model assumes release at the turret pivot in the horizontal plane.
     * A significant turret-relative barrel offset requires extending the model.
     */
    // Turret pivot from the CAD, expressed relative to the configured odometry origin.
    // This retains the model's release-at-pivot assumption; it is not a measured muzzle offset.
    public static volatile double shooterForwardInches = -2.784 / 25.4;
    public static volatile double shooterLeftInches = 0.100 / 25.4;

    /** Set these to motion bounds actually validated with the completed launcher. */
    public static volatile double maxRobotSpeedInchesPerSec = Double.NaN;
    public static volatile double maxAngularSpeedRadPerSec = Double.NaN;
    public static volatile double maxAccelerationInchesPerSec2 = Double.NaN;
    /** Highest RPM permitted for this shooter, not an assumed motor free speed. */
    public static volatile double maximumRpm = Double.NaN;

    /** Measured conservative turret speed and extra settling time, without position feedback. */
    public static volatile double turretDegreesPerSec = Double.NaN;
    public static volatile double turretSettleSec = Double.NaN;

    public static volatile double aimToleranceDeg = 1.5;
    public static volatile double maxPoseAgeSec = 0.1;
    public static volatile double maxVisionAgeSec = 0.15;
    public static volatile double rpmToleranceFraction = 0.02;
    public static volatile double readyHoldSec = 0.15;
}
