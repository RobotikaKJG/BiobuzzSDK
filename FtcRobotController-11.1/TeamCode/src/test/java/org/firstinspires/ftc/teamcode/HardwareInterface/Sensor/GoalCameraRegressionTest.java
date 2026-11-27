package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Pure camera geometry/history checks; run main() with the four corresponding sensor classes. */
public final class GoalCameraRegressionTest {
    private static final long MS = 1_000_000L;
    private static final long BASE = 1_000_000_000L;

    public static void main(String[] args) {
        unconfirmedMountCannotProduceAutomaticObservations();
        turretYawRotatesTheViewAndCameraPosition();
        mountingYawDoesNotRotateTheMeasuredCameraPosition();
        pitchDeterminesHorizontalRangeAndAbsoluteHeight();
        clockwiseRollRecoversRightDownAndHeight();
        rollCombinesWithPitchAndTurretRotation();
        rollChangesInvalidateTheCachedMount();
        robotAndTurretRotationProduceTheSameFieldTarget();
        captureAngleInterpolatesAcrossSignedWrap();
        missingStaleAndUnknownHistoryAreRejected();
        ringHistoryRetainsRecentSamples();
        System.out.println("Goal camera regressions passed (11 checks)");
    }

    private static GoalCameraCalibration.Mount mount(double yaw, double forward, double left,
                                                    double pivotForward, double pivotLeft,
                                                    double pitch, double height) {
        return new GoalCameraCalibration.Mount(true, yaw, forward, left, pivotForward, pivotLeft,
                pitch, height);
    }

    private static void unconfirmedMountCannotProduceAutomaticObservations() {
        check(GoalCameraCalibration.getConfirmedMount() == null, "default mounting requires measurements");
        check(!mount(Double.NaN, 0, 0, 0, 0, 0, 10).isValid(), "unknown yaw rejected");
        check(!mount(0, 0, 0, 0, 0, 90, 10).isValid(), "vertical camera rejected");
        check(!mount(0, 0, 0, 0, 0, 0, 0).isValid(), "unknown height rejected");
    }

    private static void turretYawRotatesTheViewAndCameraPosition() {
        double[] opening = mount(0, 2, 1, 3, 4, 0, 10)
                .openingInRobot(new double[]{0, 0, 0.254}, Math.PI / 2);
        close(2, opening[0], "left camera offset rotates toward robot rear");
        close(16, opening[1], "view and forward camera offset rotate toward robot left");
        close(10, opening[2], "height unaffected by yaw");
    }

    private static void mountingYawDoesNotRotateTheMeasuredCameraPosition() {
        double[] opening = mount(90, 2, 1, 3, 4, 0, 10)
                .openingInRobot(new double[]{0, 0, 0.254}, 0);
        close(5, opening[0], "mount translation measured in turret coordinates");
        close(15, opening[1], "mount yaw rotates view only");
    }

    private static void pitchDeterminesHorizontalRangeAndAbsoluteHeight() {
        double[] opening = mount(0, 0, 0, 0, 0, 30, 10)
                .openingInRobot(new double[]{0.0508, 0, 0.254}, 0);
        close(10 * Math.cos(Math.PI / 6), opening[0], "horizontal component from pitch");
        close(-2, opening[1], "camera right becomes robot right");
        close(15, opening[2], "absolute height includes camera height");
    }

    private static void clockwiseRollRecoversRightDownAndHeight() {
        // A target 10 in forward, 2 in right and 5 in above the lens. Clockwise
        // camera roll turns its observed image coordinates; the physical target stays put.
        for (int direction : new int[]{-1, 1}) {
            GoalCameraCalibration.Mount rolled = new GoalCameraCalibration.Mount(
                    true, 0, 0, 0, 0, 0, 0, direction * 90, 10);
            double[] observed = {-direction * 0.127, -direction * 0.0508, 0.254};
            double[] opening = rolled.openingInRobot(observed, 0);
            close(10, opening[0], "roll preserves physical forward range");
            close(-2, opening[1], "roll recovers physical right offset");
            close(15, opening[2], "roll recovers absolute target height");
            close(15, rolled.openingHeightInches(observed), "height-only path uses roll too");
        }
    }

    private static void rollCombinesWithPitchAndTurretRotation() {
        GoalCameraCalibration.Mount rolled = new GoalCameraCalibration.Mount(
                true, 0, 2, 1, 3, 4, 30, 37, 10);
        // Independent projection of a point 12 in forward, 4 in right and 6 in
        // above the lens into a camera pitched up 30 deg and rolled clockwise 37 deg.
        double[] observed = {0.09342906354862891, -0.044838083366992076, 0.3401645430734969};
        double[] opening = rolled.openingInRobot(observed, Math.PI / 2);
        close(6, opening[0], "rolled view and lens offset rotate around turret pivot");
        close(18, opening[1], "physical left coordinate combines pitch, roll and turret yaw");
        close(16, opening[2], "turret yaw does not alter recovered height");
    }

    private static void rollChangesInvalidateTheCachedMount() {
        GoalCameraCalibration.Mount oldConstructor = mount(0, 0, 0, 0, 0, 30, 10);
        GoalCameraCalibration.Mount zeroRoll = new GoalCameraCalibration.Mount(
                true, 0, 0, 0, 0, 0, 30, 0, 10);
        GoalCameraCalibration.Mount rolled = new GoalCameraCalibration.Mount(
                true, 0, 0, 0, 0, 0, 30, 37, 10);
        GoalCameraCalibration.Mount sameRoll = new GoalCameraCalibration.Mount(
                true, 0, 0, 0, 0, 0, 30, 37, 10);
        check(oldConstructor.sameAs(zeroRoll), "old constructor retains zero-roll mounting");
        check(!zeroRoll.sameAs(rolled), "changed roll invalidates cached geometry");
        check(rolled.sameAs(sameRoll), "identical roll preserves matching geometry");
        check(!new GoalCameraCalibration.Mount(true, 0, 0, 0, 0, 0, 30, Double.NaN, 10).isValid(),
                "unknown camera roll rejected");
    }

    private static void robotAndTurretRotationProduceTheSameFieldTarget() {
        GoalTargetTracker tracker = new GoalTargetTracker(1, 1);
        GoalCameraCalibration.Mount mount = mount(0, 0, 0, 0, 0, 0, 10);
        // Robot rotates while the turret counter-rotates: the camera keeps seeing field +Y.
        for (int i = 0; i < 4; i++) tracker.recordPose(BASE + i * 20 * MS, 0, 0, i * Math.PI / 6);
        for (int i = 0; i < 3; i++) {
            double[] vector = mount.openingInRobot(new double[]{0, 0, 2.54}, Math.PI / 2 - i * Math.PI / 6);
            boolean accepted = tracker.observe(BASE + i * 20 * MS, vector[0], vector[1], BASE + 60 * MS);
            check(accepted == (i == 2), "consistent rotated observations require confirmation");
        }
        close(0, tracker.getTargetPosition().xIn, "field target X stable through robot rotation");
        close(100, tracker.getTargetPosition().yIn, "field target Y stable through turret rotation");
    }

    private static void captureAngleInterpolatesAcrossSignedWrap() {
        GoalTurretAngleHistory history = new GoalTurretAngleHistory();
        history.record(BASE, Math.toRadians(179));
        history.record(BASE + 20 * MS, Math.toRadians(-179));
        close(Math.PI, history.angleAt(BASE + 10 * MS, BASE + 20 * MS), "shortest signed wrap interpolation");
    }

    private static void missingStaleAndUnknownHistoryAreRejected() {
        GoalTurretAngleHistory history = new GoalTurretAngleHistory();
        check(Double.isNaN(history.angleAt(BASE, BASE)), "empty history rejected");
        history.record(BASE, 0);
        history.record(BASE + 20 * MS, Double.NaN);
        history.record(BASE + 40 * MS, 0.1);
        check(Double.isNaN(history.angleAt(BASE + 10 * MS, BASE + 40 * MS)), "unknown after bound rejected");
        check(Double.isNaN(history.angleAt(BASE + 30 * MS, BASE + 40 * MS)), "unknown before bound rejected");
        check(Double.isNaN(history.angleAt(BASE + 40 * MS, BASE + 100 * MS)), "stale newest sample rejected");
        history.record(BASE + 200 * MS, 0.2);
        check(Double.isNaN(history.angleAt(BASE + 100 * MS, BASE + 200 * MS)), "large interpolation gap rejected");
        check(Double.isNaN(history.angleAt(BASE, BASE + 200 * MS)), "old capture rejected");
        check(Double.isNaN(history.angleAt(BASE + 201 * MS, BASE + 200 * MS)), "future rejected");
        history.reset();
        check(Double.isNaN(history.angleAt(BASE + 200 * MS, BASE + 200 * MS)), "reset clears history");
    }

    private static void ringHistoryRetainsRecentSamples() {
        GoalTurretAngleHistory history = new GoalTurretAngleHistory();
        for (int i = 0; i < 300; i++) history.record(BASE + i * MS, i * 0.001);
        close(0.2905, history.angleAt(BASE + 290 * MS + MS / 2, BASE + 299 * MS), "wrapped ring interpolation");
        check(Double.isNaN(history.angleAt(BASE, BASE + 299 * MS)), "overwritten sample rejected");
    }

    private static void check(boolean condition, String description) {
        if (!condition) throw new AssertionError(description);
    }

    private static void close(double expected, double actual, String description) {
        if (!Double.isFinite(actual) || Math.abs(expected - actual) > 1e-7) {
            throw new AssertionError(description + ": expected " + expected + ", got " + actual);
        }
    }
}
