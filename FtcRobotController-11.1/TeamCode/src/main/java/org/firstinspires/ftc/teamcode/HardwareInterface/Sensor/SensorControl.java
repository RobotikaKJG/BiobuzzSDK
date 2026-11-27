package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.GamepadIndexValues;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.EdgeDetection;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Consumer;

public class SensorControl {
    public static final int GOAL_CALIBRATION_PIPELINE = 3;
    private static final String PINPOINT_NAME = "pinpointIMU";
    private static final String LIMELIGHT_NAME = "limelight";

    private final Limelight3A limelight;
    private volatile String goalVisionStatus = "Waiting for pipeline 3";
    private long lastGoalVisionMonitorNs;
    private final GoalVisionFrameTracker goalVisionFrames = new GoalVisionFrameTracker();
    private final Object goalRefreshLock = new Object();
    private boolean goalRefreshCancelled;
    private final GoalTargetTracker goalTargetTracker;
    private final GoalTurretAngleHistory turretAngleHistory = new GoalTurretAngleHistory();
    private volatile boolean automaticCameraGeometryEnabled;
    private volatile int goalClusterOverride;
    private GoalCameraCalibration.Mount lastAutomaticCameraMount;
    private GoalCameraCalibration.Mount acceptedAutomaticCameraMount;
    private volatile int minimumGoalCalibrationTags = 2;
    private volatile boolean upperFieldGoal;
    private long lastGoalCalibrationNs;
    private double previousVisionHeadingError = Double.NaN;
    private int consistentHeadingFrames;
    private long lastVisionHeadingNs;
    private volatile double goalObservedHeightInches = Double.NaN;
    private volatile double goalCalibrationFrameAgeMs = Double.NaN;
    private volatile long goalCalibrationCount;
    private volatile String goalCalibrationStatus = "Waiting for 3D cluster observations";
    // Guarded by goalRefreshLock. Only validated observations of the selected goal
    // can make a shooting observation fresh; unrelated camera frames cannot.
    private long acceptedGoalCaptureNs;
    private long goalShotBoundaryNs;
    private double acceptedGoalHeightInches = Double.NaN;
    private volatile ShotObservation shotObservation = ShotObservation.unavailable();

    /** One coherent input for automatic shooting, in field inches and radians. */
    public static final class ShotObservation {
        public final long timestampNs;
        public final long velocityTimestampNs;
        public final long goalCaptureNs;
        public final double xIn;
        public final double yIn;
        public final double headingRad;
        public final double vxInPerSec;
        public final double vyInPerSec;
        public final double omegaRadPerSec;
        public final double goalXIn;
        public final double goalYIn;
        public final double goalHeightIn;

        public ShotObservation(long timestampNs, long velocityTimestampNs, long goalCaptureNs,
                               double xIn, double yIn, double headingRad,
                               double vxInPerSec, double vyInPerSec, double omegaRadPerSec,
                               double goalXIn, double goalYIn, double goalHeightIn) {
            this.timestampNs = timestampNs;
            this.velocityTimestampNs = velocityTimestampNs;
            this.goalCaptureNs = goalCaptureNs;
            this.xIn = xIn;
            this.yIn = yIn;
            this.headingRad = headingRad;
            this.vxInPerSec = vxInPerSec;
            this.vyInPerSec = vyInPerSec;
            this.omegaRadPerSec = omegaRadPerSec;
            this.goalXIn = goalXIn;
            this.goalYIn = goalYIn;
            this.goalHeightIn = goalHeightIn;
        }

        private static ShotObservation unavailable() {
            return new ShotObservation(0, 0, 0, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        }
    }

    public ShotObservation getShotObservation() {
        synchronized (goalRefreshLock) {
            if (automaticCameraGeometryEnabled && (acceptedAutomaticCameraMount == null
                    || !acceptedAutomaticCameraMount.sameAs(GoalCameraCalibration.getConfirmedMount()))) {
                return ShotObservation.unavailable();
            }
        }
        return shotObservation;
    }

    public void recordTurretAngle(long timestampNs, double physicalAngleRadians) {
        turretAngleHistory.record(timestampNs, physicalAngleRadians);
    }

    /** Enables the measured rotating-camera path for dedicated shooting/calibration modes. */
    public void configureCameraForAutomaticShooting(boolean enabled) {
        synchronized (goalRefreshLock) {
            if (automaticCameraGeometryEnabled == enabled) return;
            automaticCameraGeometryEnabled = enabled;
            lastAutomaticCameraMount = null;
            turretAngleHistory.reset();
            invalidateGoalShotReference(System.nanoTime());
        }
    }

    /** Overrides field-half selection; zero restores the normal alliance/field-half selection. */
    public void setGoalClusterOverride(int firstTagId) {
        if (firstTagId != 0 && !GoalVisionCalibration.isGoalTag(firstTagId, firstTagId)) {
            throw new IllegalArgumentException("Expected a goal cluster first tag or zero");
        }
        synchronized (goalRefreshLock) {
            if (goalClusterOverride == firstTagId) return;
            goalClusterOverride = firstTagId;
            long now = System.nanoTime();
            invalidateGoalShotReference(now);
            if (firstTagId != 0) {
                double goalX = firstTagId < 38 ? RedXInches : BlueXInches;
                double goalY = firstTagId == 30 ? RedYInches : firstTagId == 34 ? RedUpperYInches
                        : firstTagId == 38 ? BlueSecondYInches : BlueYInches;
                if (firstTagId == 38) goalX = BlueSecondXInches;
                goalTargetTracker.selectGoal(now, goalX, goalY);
            } else {
                Pose pose = pedroLocalizer.getPose();
                upperFieldGoal = !(pose.getY() > GOAL_SWITCH_Y_INCHES);
                updateGoalForPose(pose, now);
            }
        }
    }

    /** Normal tracking uses two tags; an explicitly enabled automatic mode may use one. */
    public void setMinimumGoalCalibrationTags(int minimumTags) {
        if (minimumTags < 1 || minimumTags > 4) {
            throw new IllegalArgumentException("Goal calibration requires 1 to 4 tags");
        }
        synchronized (goalRefreshLock) {
            if (minimumGoalCalibrationTags != minimumTags) {
                minimumGoalCalibrationTags = minimumTags;
                invalidateGoalShotReference(System.nanoTime());
            }
        }
    }

    private final EdgeDetection edgeDetection;
    private final PinpointLocalizer pedroLocalizer;
    public GoBildaIndicator indicator1;
    public GoBildaIndicator indicator2;

    private final InfraRedSensor[] infraRedSensors;

    // Set on the control loop (AutoResetPosControl) and read on
    // the turret loop, which owns updateLocalizer()/applyContinuousVisionFusion(). Without
    // volatile the turret loop can miss the flag entirely and keep fusing vision over the
    // pose the reset just wrote, so the reset silently does nothing.
    private volatile boolean isResetting = false;

    private double flywheelOffset = 0.0;

    // Goal coordinates in INCHES
    public static final double RedXInches = 57.5;
    public static final double RedYInches = 51.0;
    public static final double RedUpperXInches = 57.5;
    public static final double RedUpperYInches = 88.0;
    public static final double GOAL_SWITCH_Y_INCHES = 70.75;
    public static final double BlueXInches = 84.4;
    public static final double BlueYInches = 86.1;
    public static final double BlueSecondXInches = 83.8;
    public static final double BlueSecondYInches = 55.4;

    private static final double FieldHalfInches = 66.93;

    // --- CONTINUOUS INJECTION STORAGE & CONFIG ---
    private static final int LimelightFrames = 7;
    // Continuous sliding windows (instead of one-shot buffers)
    private final List<Double> rollingX = new ArrayList<>();
    private final List<Double> rollingY = new ArrayList<>();
    private final List<Double> rollingYaw = new ArrayList<>();

    // Safety Thresholds
    private static final double MAX_ALLOWED_DISTANCE_IN = 120.0;  // Don't trust far away tags
    private static final double MIN_ALLOWED_DISTANCE_IN = 10.0;  // Don't trust if too close to lens
    private static final double LINEAR_VELOCITY_THRESHOLD = 6.0; // Inches per second max
    private static final double ANGULAR_VELOCITY_THRESHOLD = Math.toRadians(10); // Max rad/s rotation
    private static final double CONTINUOUS_FUSION_ALPHA = 0.02;

    // Velocity Tracking variables
    private Pose lastPose = new Pose(0, 0, 0);
    private long lastVelocityUpdateNs = System.nanoTime();
    private long velocityTimestampNs;
    private double robotSignedAngularVelocityRadPerSec = Double.NaN;
    public volatile double robotVelocityXInPerSec = 0.0;
    public volatile double robotVelocityYInPerSec = 0.0;
    private volatile double robotLinearVelocityInPerSec = 0.0;
    private volatile double robotAngularVelocityRadPerSec = 0.0;

    private static final long LIMELIGHT_RESET_TIMEOUT_MS = 3000;
    private long resetStartTimeMs = -1;
    private final List<Double> limelightXReadingsIn = new ArrayList<>();
    private final List<Double> limelightYReadingsIn = new ArrayList<>();
    private final List<Double> limelightYawReadingsRad = new ArrayList<>();

    // Fusion tuning: how much we nudge towards vision per frame (0.02 = 2% vision, 98% odometry)

    public SensorControl(HardwareMap hardwareMap, EdgeDetection edgeDetection, PinpointLocalizer pedroLocalizer) {
        this.pedroLocalizer = pedroLocalizer;
        this.edgeDetection = edgeDetection;
        upperFieldGoal = GlobalVariables.alliance == Alliance.Blue;
        goalTargetTracker = new GoalTargetTracker(
                GlobalVariables.alliance == Alliance.Red ? RedXInches : BlueXInches,
                GlobalVariables.alliance == Alliance.Red ? RedYInches : BlueYInches);

        infraRedSensors = getInfraRedSensors(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        indicator1 = new GoBildaIndicator(hardwareMap.get(Servo.class, "led1"));
        indicator2 = new GoBildaIndicator(hardwareMap.get(Servo.class, "led2"));

        setInitialLocalisationAngle();
    }

    /**
     * Indexed by {@link InfraRedSensors} ordinal — keep this array in the same order as
     * that enum. Config names must match the Robot Controller configuration; the digital
     * port each one occupies is set there, not here.
     */
    private InfraRedSensor[] getInfraRedSensors(HardwareMap hardwareMap) {
        final InfraRedSensor[] infraRedSensors = new InfraRedSensor[]{
                hardwareMap.get(InfraRedSensor.class, "infraTransfer1"),  // digital port 3
                hardwareMap.get(InfraRedSensor.class, "infraTransfer2"),  // digital port 5
                hardwareMap.get(InfraRedSensor.class, "infraIntake1"),    // digital port 6
                hardwareMap.get(InfraRedSensor.class, "infraIntake2")     // digital port 7
        };

        for (InfraRedSensor sensor : infraRedSensors) {
            sensor.setMode(InfraRedSensor.SwitchConfig.NC);
        }
        return infraRedSensors;
    }

    private void setInitialLocalisationAngle() {
        if (!GlobalVariables.wasAutonomous) {
            if (GlobalVariables.alliance == Alliance.Red) {
                // Pedro heading 0 points along +X; red starts facing field +Y.
                pedroLocalizer.setPose(new Pose(56, 8, getAllianceStartHeadingRadians()));
            } else {
                // Measured blue start, facing field -Y toward the upper goal.
                pedroLocalizer.setPose(new Pose(85.5, 133.5, getAllianceStartHeadingRadians()));
            }
        } else {
            pedroLocalizer.setPose(GlobalVariables.lastPose);
        }
        lastPose = pedroLocalizer.getPose();
        long now = System.nanoTime();
        updateGoalForPose(lastPose, now);
        goalTargetTracker.recordPose(now, lastPose.getX(), lastPose.getY(), lastPose.getHeading());
    }

    private void updateGoalForPose(Pose pose, long nowNs) {
        if (goalClusterOverride != 0) return;
        if (!Double.isFinite(pose.getY())) return;
        // At the line itself, keep the previous goal until the robot crosses it.
        if (pose.getY() == GOAL_SWITCH_Y_INCHES) return;
        boolean nextUpperGoal = pose.getY() > GOAL_SWITCH_Y_INCHES;
        if (nextUpperGoal == upperFieldGoal) return;
        double goalX;
        double goalY;
        if (GlobalVariables.alliance == Alliance.Red) {
            goalX = nextUpperGoal ? RedUpperXInches : RedXInches;
            goalY = nextUpperGoal ? RedUpperYInches : RedYInches;
        } else {
            goalX = nextUpperGoal ? BlueXInches : BlueSecondXInches;
            goalY = nextUpperGoal ? BlueYInches : BlueSecondYInches;
        }
        synchronized (goalRefreshLock) {
            goalTargetTracker.selectGoal(nowNs, goalX, goalY);
            invalidateGoalShotReference(nowNs);
            goalRefreshCancelled |= resetStartTimeMs >= 0;
            resetStartTimeMs = -1;
            upperFieldGoal = nextUpperGoal;
        }
        previousVisionHeadingError = Double.NaN;
        consistentHeadingFrames = 0;
        lastVisionHeadingNs = 0;
        goalObservedHeightInches = Double.NaN;
        lastGoalCalibrationNs = 0;
        lastGoalVisionMonitorNs = 0;
        goalCalibrationStatus = GlobalVariables.alliance + " goal changed; waiting for tags "
                + getActiveGoalTagRange();
    }

    /** First tag of the currently selected cluster, including an explicit calibration override. */
    public int getActiveGoalFirstTag() {
        if (goalClusterOverride != 0) return goalClusterOverride;
        if (GlobalVariables.alliance == Alliance.Red) {
            return upperFieldGoal ? GoalVisionCalibration.AUDIENCE_FIRST_TAG_ID : GoalVisionCalibration.FIRST_TAG_ID;
        }
        return upperFieldGoal ? GoalVisionCalibration.BLUE_FIRST_TAG_ID
                : GoalVisionCalibration.BLUE_AUDIENCE_FIRST_TAG_ID;
    }

    private String getActiveGoalTagRange() {
        int first = getActiveGoalFirstTag();
        return first + "-" + (first + 3);
    }

    private double getAllianceStartHeadingRadians() {
        return Math.toRadians(GlobalVariables.alliance == Alliance.Red ? 90.0 : 270.0);
    }

    public void setResetting(boolean reset) {
        isResetting = reset;
    }

    public boolean isInfraRedObstructed(InfraRedSensors sensor) {
        return infraRedSensors[sensor.ordinal()].isObstructed();
    }

    public void setLEDColor(GoBildaIndicator.Color color) {
        indicator1.setColor(color);
        indicator2.setColor(color);
    }

    //
    //  pedroLocalizer Loop Updates
    //

    public void updateLocalizer() {
        pedroLocalizer.update();
        Pose current = pedroLocalizer.getPose();
        long now = System.nanoTime();
        updateGoalForPose(current, now);
        goalTargetTracker.recordPose(now, current.getX(), current.getY(), current.getHeading());
        updateGoalVisionMonitor();
        GlobalVariables.lastPose = pedroLocalizer.getPose();

        calculateRobotVelocity();
        if (GOAL_CALIBRATION_PIPELINE == 3) {
            applyGoalClusterCalibration();
        } else {
            applyContinuousVisionFusion();
        }
        publishShotObservation(now);
    }

    private void publishShotObservation(long poseTimestampNs) {
        synchronized (goalRefreshLock) {
            Pose pose = pedroLocalizer.getPose();
            GoalTargetTracker.TargetPosition target = goalTargetTracker.getTargetPosition();
            boolean visionTarget = goalTargetTracker.hasVisionTarget();
            shotObservation = new ShotObservation(poseTimestampNs, velocityTimestampNs,
                    visionTarget ? acceptedGoalCaptureNs : 0,
                    pose.getX(), pose.getY(), pose.getHeading(), robotVelocityXInPerSec,
                    robotVelocityYInPerSec, robotSignedAngularVelocityRadPerSec,
                    target.xIn, target.yIn, visionTarget ? acceptedGoalHeightInches : Double.NaN);
        }
    }

    /** Call while holding goalRefreshLock when the reference or coordinate frame changes. */
    private void invalidateGoalShotReference(long nowNs) {
        acceptedGoalCaptureNs = 0;
        acceptedGoalHeightInches = Double.NaN;
        acceptedAutomaticCameraMount = null;
        goalShotBoundaryNs = nowNs;
        shotObservation = ShotObservation.unavailable();
    }

    private void invalidateShotMotion() {
        velocityTimestampNs = 0;
        robotSignedAngularVelocityRadPerSec = Double.NaN;
        robotVelocityXInPerSec = Double.NaN;
        robotVelocityYInPerSec = Double.NaN;
        // Existing stationary-only fusion must also reject an unknown velocity.
        robotLinearVelocityInPerSec = Double.POSITIVE_INFINITY;
        robotAngularVelocityRadPerSec = Double.POSITIVE_INFINITY;
    }

    /**
     * Calculates current velocities from the odometry pedroLocalizer to ensure
     * we are stationary before injecting vision data.
     */
    public void calculateRobotVelocity() {
        long currentTimeNs = System.nanoTime();
        double dt = (currentTimeNs - lastVelocityUpdateNs) / 1e9;

        if (dt > 0.005) { // Protect against divide-by-zero
            Pose currentPose = pedroLocalizer.getPose();

            Pose poseVelocity = pedroLocalizer.getVelocity();
            double dx = currentPose.getX() - lastPose.getX();
            double dy = currentPose.getY() - lastPose.getY();
            double dHeading = normalizeRadians(currentPose.getHeading() - lastPose.getHeading());

            double vx = poseVelocity == null ? dx / dt : poseVelocity.getX();
            double vy = poseVelocity == null ? dy / dt : poseVelocity.getY();
            double omega = poseVelocity == null ? dHeading / dt : poseVelocity.getHeading();
            boolean valid = Double.isFinite(currentPose.getX()) && Double.isFinite(currentPose.getY())
                    && Double.isFinite(currentPose.getHeading()) && Double.isFinite(vx)
                    && Double.isFinite(vy) && Double.isFinite(omega)
                    && (poseVelocity != null || dt <= 0.5);
            if (valid) {
                robotVelocityXInPerSec = vx;
                robotVelocityYInPerSec = vy;
                robotSignedAngularVelocityRadPerSec = omega;
                robotLinearVelocityInPerSec = Math.hypot(vx, vy);
                robotAngularVelocityRadPerSec = Math.abs(omega);
                velocityTimestampNs = currentTimeNs;
            } else {
                invalidateShotMotion();
            }

            lastPose = currentPose;
            lastVelocityUpdateNs = currentTimeNs;
        }
    }

    /**
     * Continuous Odometry Injection Pipeline
     * Filters noise based on velocity, distance, orientation, and a rolling trimmed average.
     */
    public void applyContinuousVisionFusion() {
        if (isResetting) return;

        // GATE 1: Speed check
        if (robotLinearVelocityInPerSec > LINEAR_VELOCITY_THRESHOLD ||
                robotAngularVelocityRadPerSec > ANGULAR_VELOCITY_THRESHOLD) {
            return;
        }

        // GATE 2: Cache Result
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }

        // GATE 3: Distance check with cached result
        double distance = getTagDistance(result);
        if (distance < MIN_ALLOWED_DISTANCE_IN || distance > MAX_ALLOWED_DISTANCE_IN) {
            return;
        }

        Pose3D botpose = result.getBotpose();
        if (botpose == null) return;

        double xIn = botpose.getPosition().x * 40.00;
        double yIn = botpose.getPosition().y * 39.37;
        double headingRad = botpose.getOrientation().getYaw(AngleUnit.RADIANS);

        double visionCalculatedX;
        double visionCalculatedY;
        double visionCalculatedHeading;

//        if (GlobalVariables.alliance == Alliance.Red) {
        visionCalculatedX = -xIn;
        visionCalculatedY = yIn;
        visionCalculatedHeading = normalizeRadians(headingRad - Math.toRadians(90));
//        } else {
//            visionCalculatedX = xIn;
//            visionCalculatedY = -yIn;
//            visionCalculatedHeading = normalizeRadians(headingRad + Math.toRadians(90));
//        }

        double visionRR_X = visionCalculatedY;
        double visionRR_Y = visionCalculatedX;

        Pose currentPose = pedroLocalizer.getPose();

        rollingX.add(visionRR_X);
        rollingY.add(visionRR_Y);
        rollingYaw.add(visionCalculatedHeading);

        if (rollingX.size() > LimelightFrames) {
            rollingX.remove(0);
            rollingY.remove(0);
            rollingYaw.remove(0);
        }

        if (rollingX.size() < LimelightFrames) return;

        double filteredVisionX = getTrimmedAverage(rollingX);
        double filteredVisionY = getTrimmedAverage(rollingY);
        double filteredVisionHeading = getTrimmedAverage(rollingYaw);

        double fusedX = currentPose.getX() + CONTINUOUS_FUSION_ALPHA * (filteredVisionX - currentPose.getX());
        double fusedY = currentPose.getY() + CONTINUOUS_FUSION_ALPHA * (filteredVisionY - currentPose.getY());
        double angleDiff = normalizeRadians(filteredVisionHeading - currentPose.getHeading());
        double fusedHeading = normalizeRadians(currentPose.getHeading() + CONTINUOUS_FUSION_ALPHA * angleDiff);

        Pose fusedPose = new Pose(fusedX, fusedY, fusedHeading);
        
        pedroLocalizer.setPose(fusedPose);
        lastPose = fusedPose; // SYNC: Prevent velocity spike
        synchronized (goalRefreshLock) {
            invalidateGoalShotReference(System.nanoTime());
            invalidateShotMotion();
        }
    }

    public void initLocalizerPose() {
        setPoseKeepingGoalReference(new Pose(0, 0, 0));
    }

    public double getLocalizerAngle() {
        double heading = pedroLocalizer.getPose().getHeading();
        return heading;
    }

    public double getDistanceFromLocalizer() {
        Pose currentPose = pedroLocalizer.getPose();
        return goalTargetTracker.getDistance(currentPose.getX(), currentPose.getY());
    }

    /**
     * Reset heading to the alliance's starting direction (keeping X/Y). The robot
     * must face that direction when options is pressed; setting field heading to
     * zero here would make forward motion count as X again.
     * Called by the turret loop, which owns the pedroLocalizer.
     */
    public void resetLocalizerAngleNow() {
        Pose current = pedroLocalizer.getPose();
        setPoseKeepingGoalReference(new Pose(current.getX(), current.getY(), getAllianceStartHeadingRadians()));
    }

    private void setPoseKeepingGoalReference(Pose newPose) {
        synchronized (goalRefreshLock) {
            Pose current = pedroLocalizer.getPose();
            pedroLocalizer.setPose(newPose);
            goalTargetTracker.rebase(current.getX(), current.getY(), current.getHeading(),
                    newPose.getX(), newPose.getY(), newPose.getHeading());
            long now = System.nanoTime();
            invalidateGoalShotReference(now);
            invalidateShotMotion();
            lastVelocityUpdateNs = now;
            updateGoalForPose(newPose, now);
            goalTargetTracker.recordPose(now, newPose.getX(), newPose.getY(), newPose.getHeading());
            previousVisionHeadingError = Double.NaN;
            consistentHeadingFrames = 0;
            lastVisionHeadingNs = 0;
            lastPose = newPose;
            GlobalVariables.lastPose = newPose;
        }
    }

    public Pose getLocalizerPose() {
        Pose pose = pedroLocalizer.getPose();
        return pose;
    }

    //
    //  Limelight
    //

    /** Tag visibility monitoring, independent of the field-pose calibration. */
    private void updateGoalVisionMonitor() {
        long now = System.nanoTime();
        if (now - lastGoalVisionMonitorNs < 100_000_000L) return;
        lastGoalVisionMonitorNs = now;
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            goalVisionStatus = "No Limelight result";
            return;
        }
        if (result.getPipelineIndex() != GOAL_CALIBRATION_PIPELINE) {
            goalVisionStatus = "Waiting for pipeline 3; current=" + result.getPipelineIndex();
            return;
        }
        long ageMs = result.getStaleness();
        if (!result.isValid() || ageMs < 0 || ageMs > 250) {
            goalVisionStatus = "No fresh tags; age=" + ageMs + " ms";
            return;
        }
        StringBuilder ids = new StringBuilder();
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                int id = tag.getFiducialId();
                if (GoalVisionCalibration.isGoalTag(id, getActiveGoalFirstTag())) {
                    if (ids.length() > 0) ids.append(',');
                    ids.append(id);
                }
            }
        }
        goalVisionStatus = ids.length() == 0 ? "Pipeline 3: no tags " + getActiveGoalTagRange()
                : "Tags " + ids + "; age=" + ageMs + " ms";
    }

    public long getGoalCalibrationCount() { return goalCalibrationCount; }
    public double getGoalObservedHeightInches() { return goalObservedHeightInches; }
    public double getGoalCalibrationFrameAgeMs() { return goalCalibrationFrameAgeMs; }
    public boolean isUpperFieldGoal() { return upperFieldGoal; }

    public String getGoalVisionStatus() {
        String targetSource;
        if (goalTargetTracker.hasManualReference()) {
            targetSource = "Manual goal reference";
        } else if (goalTargetTracker.hasVisionTarget()) {
            targetSource = "Saved CELL opening";
        } else {
            targetSource = "Configured goal coordinates";
        }
        String goalSelection = GlobalVariables.alliance + (upperFieldGoal ? " upper goal" : " lower goal");
        if (goalClusterOverride != 0) goalSelection = GlobalVariables.alliance + " fixed goal cluster";
        goalSelection += "; goal tags " + getActiveGoalTagRange();
        return goalVisionStatus + "; " + goalSelection + "; " + targetSource + "; " + goalCalibrationStatus
                + "; corrections=" + goalCalibrationCount;
    }

    /** The driver has centered the turret and pointed it at the goal from the current location. */
    public boolean calibrateTurretGoalForward() {
        return calibrateTurretGoal(0.0);
    }

    /** Saves the driver's turret alignment using its geometric angle before aiming trim, in degrees. */
    public boolean calibrateTurretGoal(double turretAngleDeg) {
        Pose current = pedroLocalizer.getPose();
        synchronized (goalRefreshLock) {
            long now = System.nanoTime();
            if (!goalTargetTracker.calibrateAim(now, current.getX(), current.getY(),
                    current.getHeading(), Math.toRadians(turretAngleDeg))) {
                goalCalibrationStatus = "Manual turret alignment waiting for valid pose, angle and distance";
                return false;
            }
            invalidateGoalShotReference(now);
            goalRefreshCancelled |= resetStartTimeMs >= 0;
            resetStartTimeMs = -1;
        }
        previousVisionHeadingError = Double.NaN;
        consistentHeadingFrames = 0;
        lastVisionHeadingNs = 0;
        goalCalibrationStatus = "Manual turret alignment accepted; X requests camera refresh";
        return true;
    }

    /** Track the moving CELL opening without treating it as a fixed robot-position landmark. */
    private void applyGoalClusterCalibration() {
        long now = System.nanoTime();
        if (now - lastGoalCalibrationNs < 50_000_000L) return;
        lastGoalCalibrationNs = now;
        boolean measuredCamera = automaticCameraGeometryEnabled;
        GoalCameraCalibration.Mount mount = measuredCamera ? GoalCameraCalibration.getConfirmedMount() : null;
        if (measuredCamera) {
            synchronized (goalRefreshLock) {
                if (mount == null) {
                    lastAutomaticCameraMount = null;
                    invalidateGoalShotReference(now);
                    goalCalibrationStatus = "Automatic camera: measure and confirm turret camera mounting";
                    return;
                }
                if (!mount.sameAs(lastAutomaticCameraMount)) {
                    invalidateGoalShotReference(now);
                    lastAutomaticCameraMount = mount;
                }
            }
        }
        LLResult result = limelight.getLatestResult();
        goalCalibrationFrameAgeMs = goalVisionFrames.getAgeMs(now);
        if (result == null || !result.isValid() || result.getPipelineIndex() != GOAL_CALIBRATION_PIPELINE
                || result.getStaleness() < 0 || result.getStaleness() > 150) {
            goalCalibrationStatus = "Odometry tracking: no fresh pipeline 3 result";
            return;
        }
        boolean newFrame = goalVisionFrames.accept(result.getTimestamp(), result.getStaleness(),
                result.getCaptureLatency(), result.getTargetingLatency(), now);
        goalCalibrationFrameAgeMs = goalVisionFrames.getAgeMs(now);
        if (!newFrame) {
            goalCalibrationStatus = "Odometry tracking: repeated or delayed camera frame";
            return;
        }
        long captureNs = now - Math.round(goalCalibrationFrameAgeMs * 1_000_000.0);
        double captureTurretAngle = measuredCamera && mount.cameraOnTurret
                ? turretAngleHistory.angleAt(captureNs, now) : 0.0;
        if (!Double.isFinite(captureTurretAngle)) {
            synchronized (goalRefreshLock) {
                invalidateGoalShotReference(now);
            }
            goalCalibrationStatus = "Automatic camera: waiting for settled capture-time turret angle";
            return;
        }
        double captureHeading = goalTargetTracker.getHeadingAt(captureNs);
        if (!Double.isFinite(captureHeading)) {
            goalCalibrationStatus = "Odometry tracking: waiting for camera-time pose history";
            return;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;
        double[][] openings = new double[4][];
        double[][] tagPositions = new double[4][];
        int firstTag = getActiveGoalFirstTag();
        int count = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (!GoalVisionCalibration.isGoalTag(id, firstTag)) continue;
            int tagIndex = id - firstTag;
            if (openings[tagIndex] != null) continue;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            org.firstinspires.ftc.robotcore.external.navigation.Position position =
                    pose.getPosition().toUnit(DistanceUnit.METER);
            double yaw = pose.getOrientation().getYaw(AngleUnit.RADIANS);
            double pitch = pose.getOrientation().getPitch(AngleUnit.RADIANS);
            double roll = pose.getOrientation().getRoll(AngleUnit.RADIANS);
            if (!Double.isFinite(position.x) || !Double.isFinite(position.y)
                    || !Double.isFinite(position.z) || position.z <= 0
                    || !Double.isFinite(yaw) || !Double.isFinite(pitch) || !Double.isFinite(roll)) continue;
            if (measuredCamera && !GoalVisionCalibration.isUpwardCellPose(mount, yaw, pitch, roll)) continue;
            double[] opening = GoalVisionCalibration.openingInCamera(id,
                    position.x, position.y, position.z, yaw, pitch, roll);
            double rangeIn = Math.sqrt(opening[0] * opening[0] + opening[1] * opening[1]
                    + opening[2] * opening[2]) / 0.0254;
            double heightIn = measuredCamera ? mount.openingInRobot(opening, captureTurretAngle)[2]
                    : GoalVisionCalibration.openingHeightInches(opening);
            if (!Double.isFinite(rangeIn) || !Double.isFinite(heightIn)
                    || rangeIn < MIN_ALLOWED_DISTANCE_IN
                    || rangeIn > GoalVisionCalibration.FIELD_SIZE_INCHES * Math.sqrt(2)
                    || heightIn <= 0 || heightIn > 80) continue;
            openings[tagIndex] = opening;
            tagPositions[tagIndex] = new double[]{position.x, position.y, position.z};
            count++;
        }
        int requiredTags = minimumGoalCalibrationTags;
        if (count < requiredTags) {
            goalCalibrationStatus = "Odometry tracking: need " + requiredTags + " valid 3D tags from "
                    + getActiveGoalTagRange();
            return;
        }
        double[] mean = new double[3];
        for (double[] opening : openings) {
            if (opening == null) continue;
            for (int axis = 0; axis < 3; axis++) mean[axis] += opening[axis] / count;
        }
        for (double[] opening : openings) {
            if (opening == null) continue;
            double separation = Math.sqrt(Math.pow(opening[0] - mean[0], 2)
                    + Math.pow(opening[1] - mean[1], 2) + Math.pow(opening[2] - mean[2], 2));
            if (separation > 4 * 0.0254) {
                goalCalibrationStatus = "Odometry tracking: cluster poses disagree";
                return;
            }
        }
        // Opening height and field position legitimately change when the CELL tips.
        double[] targetVector = measuredCamera ? mount.openingInRobot(mean, captureTurretAngle)
                : GoalVisionCalibration.openingInRobot(mean);
        goalObservedHeightInches = measuredCamera ? targetVector[2]
                : GoalVisionCalibration.openingHeightInches(mean);
        synchronized (goalRefreshLock) {
            // The control thread can increase the requirement while this frame is processed.
            if (count < minimumGoalCalibrationTags || measuredCamera != automaticCameraGeometryEnabled) return;
            if (!goalTargetTracker.observe(captureNs, targetVector[0], targetVector[1], now)) {
                goalCalibrationStatus = goalTargetTracker.hasManualReference()
                        ? "Manual reference active; X requests camera refresh"
                        : "Odometry tracking: confirming consistent opening observations";
                return;
            }
            if (captureNs > goalShotBoundaryNs && goalTargetTracker.hasVisionTarget()) {
                acceptedGoalCaptureNs = captureNs;
                acceptedGoalHeightInches = goalObservedHeightInches;
                acceptedAutomaticCameraMount = measuredCamera ? mount : null;
            }
        }
        goalCalibrationCount++;
        goalCalibrationStatus = "CELL opening refreshed with camera motion compensation";
        // The legacy row-heading correction assumes a fixed chassis camera at yaw 180.
        if (!measuredCamera) correctHeadingFromGoalRow(tagPositions, captureHeading, captureNs);
    }

    private void correctHeadingFromGoalRow(double[][] tagPositions, double captureHeading, long captureNs) {
        double observedHeading = GoalVisionCalibration.rowHeadingRadians(tagPositions, captureHeading);
        double error = normalizeRadians(observedHeading - captureHeading);
        // A wide, horizontal row gives a heading observation independently of CELL tilt.
        // Reject large inconsistencies with the configured mounting/field axes.
        if (!Double.isFinite(error) || Math.abs(error) > Math.toRadians(30)) {
            consistentHeadingFrames = 0;
            previousVisionHeadingError = Double.NaN;
            lastVisionHeadingNs = 0;
            return;
        }
        if (Double.isFinite(previousVisionHeadingError)
                && captureNs > lastVisionHeadingNs && captureNs - lastVisionHeadingNs < 300_000_000L
                && Math.abs(normalizeRadians(error - previousVisionHeadingError)) < Math.toRadians(3)) {
            consistentHeadingFrames++;
        } else {
            consistentHeadingFrames = 1;
        }
        previousVisionHeadingError = error;
        lastVisionHeadingNs = captureNs;
        if (consistentHeadingFrames < 3 || Math.abs(error) < Math.toRadians(0.1)) return;
        double correction = Math.max(-Math.toRadians(2), Math.min(Math.toRadians(2), error * 0.25));
        Pose current = pedroLocalizer.getPose();
        setPoseKeepingGoalReference(new Pose(current.getX(), current.getY(),
                current.getHeading() + correction));
        goalCalibrationStatus = "CELL opening refreshed; tag-row heading correction accepted";
    }

    public void initLimelight(int pipelineNr) {
        limelight.start();
        limelight.pipelineSwitch(pipelineNr);
    }

    public LLResult limelightResult() {
        LLResult result = limelight.getLatestResult();
        return result;
    }

    /**
     * Read-only geometry preview for physical mounting checks. Uses unconfirmed mounting values,
     * never updates accepted goal observations, and never authorizes automatic aiming or feeding.
     * Turret yaw is deliberately zero: range around its pivot and opening height do not need
     * capture-time turret orientation. The reported bearing is relative to that turret frame.
     */
    public GoalCameraPreview.Result getGoalCameraCalibrationPreview(int firstTagId) {
        return getGoalCameraCalibrationPreview(limelight.getLatestResult(), firstTagId);
    }

    /** Same read-only preview for a caller's exact frame, allowing timestamp-based sample deduplication. */
    public GoalCameraPreview.Result getGoalCameraCalibrationPreview(LLResult result, int firstTagId) {
        if (result == null || !result.isValid()
                || result.getPipelineIndex() != GOAL_CALIBRATION_PIPELINE) {
            return GoalCameraPreview.Result.unavailable("Waiting for valid pipeline 3 tags");
        }
        double transportAgeMs = result.getStaleness();
        double captureMs = result.getCaptureLatency();
        double targetingMs = result.getTargetingLatency();
        if (!Double.isFinite(result.getTimestamp()) || result.getTimestamp() <= 0
                || !Double.isFinite(transportAgeMs) || transportAgeMs < 0
                || !Double.isFinite(captureMs) || captureMs < 0
                || !Double.isFinite(targetingMs) || targetingMs < 0
                || transportAgeMs + captureMs + targetingMs > 150.0) {
            return GoalCameraPreview.Result.unavailable("Camera frame is delayed or has invalid timing");
        }
        List<GoalCameraPreview.Target> targets = new ArrayList<>();
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                if (!GoalVisionCalibration.isGoalTag(tag.getFiducialId(), firstTagId)) continue;
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose == null) continue;
                org.firstinspires.ftc.robotcore.external.navigation.Position position =
                        pose.getPosition().toUnit(DistanceUnit.METER);
                targets.add(new GoalCameraPreview.Target(tag.getFiducialId(),
                        position.x, position.y, position.z,
                        pose.getOrientation().getYaw(AngleUnit.RADIANS),
                        pose.getOrientation().getPitch(AngleUnit.RADIANS),
                        pose.getOrientation().getRoll(AngleUnit.RADIANS)));
            }
        }
        return GoalCameraPreview.evaluate(GoalCameraCalibration.getNumericalMount(), firstTagId, targets, true);
    }

    public boolean resetLocalizerWithLimelight() {
        if (GOAL_CALIBRATION_PIPELINE == 3) {
            synchronized (goalRefreshLock) {
                if (goalRefreshCancelled) {
                    goalRefreshCancelled = false;
                    return true;
                }
                long now = System.currentTimeMillis();
                if (resetStartTimeMs < 0) {
                    resetStartTimeMs = now;
                    goalTargetTracker.requestRefresh();
                }
                if (goalTargetTracker.consumeRefreshFinished()) {
                    resetStartTimeMs = -1;
                    return true;
                }
                if (now - resetStartTimeMs > LIMELIGHT_RESET_TIMEOUT_MS) {
                    goalTargetTracker.cancelRefresh();
                    resetStartTimeMs = -1;
                    goalCalibrationStatus = "Goal refresh timed out: need fresh 3D tags";
                    return true;
                }
                return false;
            }
        }
        if (resetStartTimeMs < 0) resetStartTimeMs = System.currentTimeMillis();

        if (System.currentTimeMillis() - resetStartTimeMs > LIMELIGHT_RESET_TIMEOUT_MS) {
            clearLimelightBuffers();
            return true;
        }

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            Pose3D botpose = result.getBotpose();
            if (botpose != null) {
                double xIn = botpose.getPosition().x * 39.37;
                double yIn = botpose.getPosition().y * 39.37;
                double headingRad = botpose.getOrientation().getYaw(AngleUnit.RADIANS);

//                if (GlobalVariables.alliance == Alliance.Red) {
                limelightXReadingsIn.add(-xIn);
                limelightYReadingsIn.add(yIn);
                limelightYawReadingsRad.add(headingRad - Math.toRadians(90));
//                } else {
//                    limelightXReadingsIn.add(xIn);
//                    limelightYReadingsIn.add(-yIn);
//                    limelightYawReadingsRad.add(headingRad + Math.toRadians(90));
//                }
            }
        }

        if (limelightXReadingsIn.size() < LimelightFrames) return false;

        double avgX = getTrimmedAverage(limelightXReadingsIn);
        double avgY = getTrimmedAverage(limelightYReadingsIn);
        double avgHeading = getTrimmedAverage(limelightYawReadingsRad);

        clearLimelightBuffers();

        Pose newPose = new Pose(avgY, avgX, avgHeading);
        pedroLocalizer.setPose(newPose);
        synchronized (goalRefreshLock) {
            invalidateGoalShotReference(System.nanoTime());
            invalidateShotMotion();
        }

        return true;
    }

    private void clearLimelightBuffers() {
        limelightXReadingsIn.clear();
        limelightYReadingsIn.clear();
        limelightYawReadingsRad.clear();
        resetStartTimeMs = -1;
    }

    public double getTagDistance() {
        LLResult result = limelight.getLatestResult();
        return getTagDistance(result);
    }

    public double getTagDistance(LLResult result) {
        double y = 0;
        int targetID = (GlobalVariables.alliance == Alliance.Red) ? 24 : 20;

        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials != null) {
                for (LLResultTypes.FiducialResult f : fiducials) {
                    if (f.getFiducialId() == targetID) {
                        Pose3D botpose = result.getBotpose();

                        // Coordinate mapping fix: ensure we use meters correctly then convert to inches
                        // Botpose coordinates are in meters
                        double botX_m = botpose.getPosition().x;
                        double botY_m = botpose.getPosition().y;
                        
                        // FieldHalfInches is in inches, convert to meters for calculation
                        double fieldHalf_m = FieldHalfInches * 0.0254;

                        double dx_m, dy_m;
                        if (GlobalVariables.alliance == Alliance.Red) {
                            dx_m = botX_m + fieldHalf_m;
                            dy_m = botY_m - fieldHalf_m;
                        } else {
                            dx_m = botX_m + fieldHalf_m;
                            dy_m = botY_m + fieldHalf_m;
                        }

                        return Math.sqrt(dx_m * dx_m + dy_m * dy_m) * 39.37; // Convert meters back to inches
                    }
                }
            }
        }
        return -1;
    }

    //
    //  Predictive shooting
    //

    public double getHoodTicksFromDegrees(double degrees) {
        return 0.02 * degrees - 0.7;
    }

    public double getFlywheelTicksFromVelocity(double velocity) {
        return 94.501 * velocity / 12 - 187.96 + flywheelOffset;
    }

    //
    //  Other Utilities
    //

    public double getTurretTargetAngleDegrees() {
        Pose currentPose = pedroLocalizer.getPose();
        return goalTargetTracker.getAngleDegrees(currentPose.getX(), currentPose.getY(),
                currentPose.getHeading());
    }

    /** True when either transfer-path IR sensor (digital port 3 or 5) sees an artifact. */
    public boolean isTransferBall() {
        return isInfraRedObstructed(InfraRedSensors.infraTransfer1)
                || isInfraRedObstructed(InfraRedSensors.infraTransfer2);
    }

    /** True when either intake IR sensor (digital port 6 or 7) sees an artifact. */
    public boolean isIntakeBall() {
        return isInfraRedObstructed(InfraRedSensors.infraIntake1)
                || isInfraRedObstructed(InfraRedSensors.infraIntake2);
    }

    private double getTrimmedAverage(List<Double> data) {
        if (data.isEmpty()) return 0;
        List<Double> copy = new ArrayList<>(data);
        Collections.sort(copy);
        if (copy.size() <= 2) {
            double sum = 0;
            for (double d : copy) sum += d;
            return sum / copy.size();
        }
        double sum = 0;
        for (int i = 1; i < copy.size() - 1; i++) {
            sum += copy.get(i);
        }
        return sum / (copy.size() - 2);
    }

    private double normalizeDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private double normalizeRadians(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }

}
