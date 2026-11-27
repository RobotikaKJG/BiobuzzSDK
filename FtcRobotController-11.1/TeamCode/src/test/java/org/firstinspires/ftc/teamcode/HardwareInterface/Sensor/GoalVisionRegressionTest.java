package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;

/** Plain-Java regressions: run main() without the Android runtime or robot hardware. */
public final class GoalVisionRegressionTest {
    private static final long SECOND = 1_000_000_000L;
    private static final long MS = 1_000_000L;

    public static void main(String[] args) {
        repeatedFramesKeepTheirOriginalCaptureAge();
        invalidOrDelayedFramesAreRejected();
        cameraTimePoseRemovesRobotMotion();
        staleObservationsCannotEstablishATarget();
        selectingAnotherGoalRejectsEarlierCaptures();
        manualReferenceNeedsAnExplicitRefresh();
        rebasePreservesThePhysicalTarget();
        targetCoordinateSnapshotsStayCoherent();
        System.out.println("Goal vision regressions passed (8 checks)");
    }

    private static void repeatedFramesKeepTheirOriginalCaptureAge() {
        GoalVisionFrameTracker frames = new GoalVisionFrameTracker();
        check(frames.accept(1, 10, 20, 5, SECOND), "first frame accepted");
        close(35, frames.getAgeMs(SECOND), "capture and processing latency included");
        check(!frames.accept(1, 0, 0, 0, SECOND + 100 * MS), "repeat rejected");
        close(135, frames.getAgeMs(SECOND + 100 * MS), "repeat did not refresh age");
        frames.reset();
        check(Double.isInfinite(frames.getAgeMs(SECOND + 100 * MS)), "reset has no fresh frame");
    }

    private static void invalidOrDelayedFramesAreRejected() {
        GoalVisionFrameTracker frames = new GoalVisionFrameTracker();
        check(!frames.accept(1, 100, 30, 21, SECOND), "total age over 150ms rejected");
        check(!frames.accept(1, -1, 0, 0, SECOND), "negative latency rejected");
        check(!frames.accept(Double.NaN, 0, 0, 0, SECOND), "invalid timestamp rejected");
        check(!frames.accept(1, 0, Double.NaN, 0, SECOND), "invalid latency rejected");
        check(frames.accept(1, 100, 30, 20, SECOND), "150ms boundary accepted");
    }

    private static void cameraTimePoseRemovesRobotMotion() {
        GoalTargetTracker tracker = new GoalTargetTracker(0, 100);
        tracker.recordPose(SECOND, 0, 0, 0);
        tracker.recordPose(SECOND + 200 * MS, 20, 0, 0);
        check(!tracker.observe(SECOND + 50 * MS, 95, 0, SECOND + 200 * MS), "first pending");
        check(!tracker.observe(SECOND + 70 * MS, 93, 0, SECOND + 200 * MS), "second pending");
        check(tracker.observe(SECOND + 90 * MS, 91, 0, SECOND + 200 * MS), "third confirmed");
        check(tracker.hasVisionTarget(), "vision source established");
        GoalTargetTracker.TargetPosition target = tracker.getTargetPosition();
        close(100, target.xIn, "capture-time position used");
        close(0, target.yIn, "field Y preserved");
        close(80, tracker.getDistance(20, 0), "current robot position used for range");
    }

    private static void staleObservationsCannotEstablishATarget() {
        GoalTargetTracker tracker = new GoalTargetTracker(10, 20);
        tracker.recordPose(SECOND, 0, 0, 0);
        tracker.recordPose(SECOND + 200 * MS, 0, 0, 0);
        check(!tracker.observe(SECOND + 49 * MS, 100, 0, SECOND + 200 * MS), "151ms rejected");
        check(!tracker.observe(SECOND + 201 * MS, 100, 0, SECOND + 200 * MS), "future rejected");
        check(!tracker.hasVisionTarget(), "invalid observations did not establish vision");
        close(10, tracker.getTargetPosition().xIn, "configured target unchanged");
    }

    private static void selectingAnotherGoalRejectsEarlierCaptures() {
        GoalTargetTracker tracker = new GoalTargetTracker(100, 0);
        tracker.recordPose(SECOND, 0, 0, 0);
        tracker.recordPose(SECOND + 200 * MS, 0, 0, 0);
        check(tracker.selectGoal(SECOND + 150 * MS, 200, 50), "goal selected");
        check(!tracker.observe(SECOND + 140 * MS, 100, 0, SECOND + 200 * MS), "old goal frame rejected");
        check(!tracker.observe(SECOND + 150 * MS, 100, 0, SECOND + 200 * MS), "boundary rejected");
        check(!tracker.hasVisionTarget(), "new selection starts without vision confirmation");
        close(200, tracker.getTargetPosition().xIn, "new goal coordinates preserved");
    }

    private static void manualReferenceNeedsAnExplicitRefresh() {
        GoalTargetTracker tracker = new GoalTargetTracker(50, 0);
        tracker.recordPose(SECOND, 0, 0, 0);
        tracker.recordPose(SECOND + 200 * MS, 0, 0, 0);
        check(tracker.calibrateAim(SECOND + 100 * MS, 0, 0, 0, Math.PI / 2), "manual accepted");
        check(tracker.hasManualReference(), "manual source established");
        check(!tracker.observe(SECOND + 110 * MS, 100, 0, SECOND + 200 * MS), "vision blocked");
        close(50, tracker.getTargetPosition().yIn, "manual physical direction preserved");
        tracker.requestRefresh();
        check(!tracker.observe(SECOND + 120 * MS, 100, 0, SECOND + 200 * MS), "refresh pending 1");
        check(!tracker.observe(SECOND + 140 * MS, 100, 0, SECOND + 200 * MS), "refresh pending 2");
        check(tracker.observe(SECOND + 160 * MS, 100, 0, SECOND + 200 * MS), "refresh confirmed");
        check(tracker.consumeRefreshFinished(), "refresh completion delivered");
        check(tracker.hasVisionTarget(), "refreshed target has vision source");
    }

    private static void rebasePreservesThePhysicalTarget() {
        GoalTargetTracker tracker = new GoalTargetTracker(100, 0);
        tracker.recordPose(SECOND, 0, 0, 0);
        tracker.rebase(0, 0, 0, 10, 20, Math.PI / 2);
        GoalTargetTracker.TargetPosition target = tracker.getTargetPosition();
        close(10, target.xIn, "target rotated and translated in X");
        close(120, target.yIn, "target rotated and translated in Y");
        close(100, tracker.getDistance(10, 20), "physical distance unchanged");
        close(0, tracker.getAngleDegrees(10, 20, Math.PI / 2), "physical relative aim unchanged");
    }

    private static void targetCoordinateSnapshotsStayCoherent() {
        GoalTargetTracker tracker = new GoalTargetTracker(100, 50);
        GoalTargetTracker.TargetPosition before = tracker.getTargetPosition();
        tracker.selectGoal(SECOND, 200, 75);
        GoalTargetTracker.TargetPosition after = tracker.getTargetPosition();
        close(100, before.xIn, "old snapshot X immutable");
        close(50, before.yIn, "old snapshot Y immutable");
        close(200, after.xIn, "new snapshot X selected");
        close(75, after.yIn, "new snapshot Y selected");
    }

    private static void check(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }

    private static void close(double expected, double actual, String message) {
        if (!Double.isFinite(actual) || Math.abs(expected - actual) > 1e-7) {
            throw new AssertionError(message + ": expected " + expected + ", got " + actual);
        }
    }
}
