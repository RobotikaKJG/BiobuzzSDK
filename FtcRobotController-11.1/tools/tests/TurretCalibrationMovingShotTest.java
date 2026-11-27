package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationMovingShotTest {
    private static final double EPSILON = 1e-8;
    private static int checks;

    public static void main(String[] args) {
        TurretCalibrationMovingShot.Solution stationary = solve(42, 9, .1, .5, 0, 0, .52, .3, 0);
        check(stationary.valid, "stationary solution valid");
        close(stationary.residualDeg, 9, "stationary bearing");
        close(stationary.correctionDeg, 9, "stationary correction");
        close(stationary.equivalentRangeIn, 42, "stationary range");

        TurretCalibrationMovingShot.Solution strafe = solve(42, 0, .08, 0, 0, 6, .52, .3, 0);
        close(strafe.residualDeg, -Math.toDegrees(Math.atan2(3.6, 42)), "left drift requires right lead");
        close(strafe.correctionDeg, -Math.toDegrees(Math.atan2(5.4, 42)), "future aim includes additional drift");
        close(strafe.equivalentRangeIn, Math.hypot(42, 3.6), "lateral lead changes equivalent range");

        TurretCalibrationMovingShot.Solution rotated = solve(42, 0, .08, Math.PI / 2, -6, 0, .52, .3, 0);
        close(rotated.residualDeg, strafe.residualDeg, "field velocity rotates into the capture turret frame");
        close(rotated.correctionDeg, strafe.correctionDeg, "rotated case gives identical correction");
        close(rotated.equivalentRangeIn, strafe.equivalentRangeIn, "rotated case gives identical range");

        TurretCalibrationMovingShot.Solution approach = solve(42, 0, .08, 0, 6, 0, .52, .3, 0);
        close(approach.residualDeg, 0, "pure approach leaves bearing unchanged");
        close(approach.equivalentRangeIn, 38.4, "approach reduces equivalent range");
        close(solve(42, 0, .08, 0, -6, 0, .52, .3, 0).equivalentRangeIn, 45.6,
                "receding increases equivalent range");

        TurretCalibrationMovingShot.Solution turning = solve(42, 2, .1, 0, 0, 0, .52, .3, .2);
        close(turning.residualDeg, 2 - Math.toDegrees(.02), "camera-frame age includes signed chassis turn");
        close(turning.correctionDeg, 2 - Math.toDegrees(.08), "future aim includes additional signed turn");
        close(turning.equivalentRangeIn, 42, "rotation does not change range without offset");
        close(solve(42, 179, .1, 0, 0, 0, .52, 0, -.4).residualDeg,
                -181 + Math.toDegrees(.04), "residual wraps at 180 degrees");

        check(!solve(Double.NaN, 0, .1, 0, 0, 0, .52, 0, 0).valid, "invalid range");
        check(!solve(42, Double.NaN, .1, 0, 0, 0, .52, 0, 0).valid, "invalid bearing");
        check(!solve(42, 0, -.1, 0, 0, 0, .52, 0, 0).valid, "negative frame age");
        check(!solve(42, 0, .1, Double.NaN, 0, 0, .52, 0, 0).valid, "invalid heading");
        check(!solve(42, 0, .1, 0, 0, Double.POSITIVE_INFINITY, .52, 0, 0).valid, "invalid field velocity");
        check(!solve(42, 0, .1, 0, 0, 0, 0, 0, 0).valid, "invalid flight time");
        check(!solve(42, 0, .1, 0, 0, 0, .52, -.1, 0).valid, "invalid lookahead");
        check(!solve(42, 0, .1, 0, 0, 0, .52, 0, Double.NaN).valid, "invalid turn rate");
        check(!solve(42, 0, 0, 0, 42, 0, 1, 0, 0).valid, "current compensation has zero aim distance");
        check(!solve(42, 0, 0, 0, 42, 0, .5, .5, 0).valid, "future compensation has zero aim distance");
        checkFieldGoalAtCurrentPose();
        checkSteeringBetweenCameraFrames();
        checkMovingFeedWindow();
        System.out.println("Turret calibration moving shot: " + checks + " checks passed");
    }

    private static void checkMovingFeedWindow() {
        double range = 109.0 / 2.54;
        double lateralSpeed = 30;
        double turnRate = Math.toRadians(-70);
        double flightTime = .52;
        long startNs = 1_000_000_000L;
        TurretCalibrationMovingAim aim = new TurretCalibrationMovingAim();
        TurretCalibrationHeadingHistory headingHistory = new TurretCalibrationHeadingHistory();
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(false);
        feed.update(startNs, false, false, false, true, true, false, true, false, false, .2);
        boolean fed = false;
        boolean heldLatchThroughDropout = false;
        boolean resumedAfterDropout = false;
        for (int timeMs = 400; timeMs <= 1140; timeMs += 20) {
            double captureTime = timeMs / 1000.0;
            double nowTime = captureTime + .04;
            double captureY = (captureTime - .85 - flightTime) * lateralSpeed;
            double nowY = (nowTime - .85 - flightTime) * lateralSpeed;
            long captureNs = startNs + timeMs * 1_000_000L;
            long nowNs = captureNs + 40_000_000L;
            headingHistory.add(captureNs, Math.atan2(-captureY - lateralSpeed * flightTime, range));
            double chassisHeading = turnRate * nowTime;
            double estimatedYaw = headingHistory.estimate(nowNs) - chassisHeading;
            TurretCalibrationMovingShot.Solution shot = TurretCalibrationMovingShot.solveAtPose(
                    range, 0, 0, nowY, chassisHeading, estimatedYaw, 0, lateralSpeed, turnRate, flightTime, .18);
            boolean inRange = shot.valid && TurretCalibrationShotRange.allowsMoving(
                    shot.equivalentRangeIn, 151.0 / 2.54);
            boolean visibleShot = inRange && timeMs != 820;
            boolean ready = aim.update(nowNs, visibleShot, true, captureNs, shot.residualDeg);
            boolean batchAimUsable = visibleShot && Math.abs(shot.residualDeg) <= 2.5;
            feed.update(nowNs, false, false, false, false, true, ready, true,
                    false, false, .2, batchAimUsable, true, true);
            if (timeMs == 820) {
                heldLatchThroughDropout = fed && feed.isLatchOpen()
                        && !feed.isIntakeRunning() && !feed.isTransferRunning();
            }
            if (timeMs > 820 && timeMs <= 900 && feed.isTransferRunning()) {
                resumedAfterDropout = true;
            }
            fed |= feed.isLatchOpen() && feed.isTransferRunning();
        }
        check(fed, "at 30 in/s and 70 deg/s, modeled alignment enables feed after the latch opens");
        check(heldLatchThroughDropout, "losing the moving shot pauses the motors without closing the latch");
        check(resumedAfterDropout, "fresh moving alignment resumes feed without a 200 ms reopening delay");
        check(feed.isAutoShotActive(), "Cross remains armed through the moving pass");
    }

    private static TurretCalibrationMovingShot.Solution solve(double rangeIn, double bearingDeg, double cameraAgeSec,
                                                             double turretHeadingRad, double fieldVx, double fieldVy,
                                                             double flightTimeSec, double lookAheadSec, double omega) {
        return TurretCalibrationMovingShot.solve(rangeIn, bearingDeg, cameraAgeSec, turretHeadingRad,
                fieldVx, fieldVy, flightTimeSec, lookAheadSec, omega);
    }

    private static void close(double actual, double expected, String reason) {
        check(Math.abs(actual - expected) <= EPSILON, reason + ": expected " + expected + ", got " + actual);
    }

    private static void check(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
        checks++;
    }

    private static void checkFieldGoalAtCurrentPose() {
        double fieldGoalX = 20;
        double fieldGoalY = 40;
        double flightSec = .52;
        double lookAheadSec = .30;
        double turnRate = .035;
        double vx = -3;
        double vy = 5;
        TurretCalibrationMovingAim confirm = new TurretCalibrationMovingAim();
        for (int millis = 0; millis <= 120; millis += 40) {
            double seconds = millis / 1000.0;
            double pivotX = 10 + vx * seconds;
            double pivotY = -2 + vy * seconds;
            double chassisYaw = Math.PI / 2 + turnRate * seconds;
            double releaseDirection = Math.atan2(fieldGoalY - pivotY - vy * flightSec,
                    fieldGoalX - pivotX - vx * flightSec);
            double measuredTurretYaw = releaseDirection - chassisYaw;
            TurretCalibrationMovingShot.Solution shot = TurretCalibrationMovingShot.solveAtPose(
                    fieldGoalX, fieldGoalY, pivotX, pivotY, chassisYaw, measuredTurretYaw,
                    vx, vy, turnRate, flightSec, lookAheadSec);
            check(shot.valid, "fixed field goal remains valid as the robot moves");
            close(shot.residualDeg, 0, "an aligned turret stays aligned despite chassis turn");
            double expectedCommand = Math.atan2(fieldGoalY - pivotY - vy * (flightSec + lookAheadSec),
                    fieldGoalX - pivotX - vx * (flightSec + lookAheadSec))
                    - chassisYaw - turnRate * lookAheadSec;
            close(measuredTurretYaw + Math.toRadians(shot.correctionDeg), expectedCommand,
                    "future correction compensates both velocity and turn without aging the field goal twice");
            long captureNs = 1_000_000_000L + millis * 1_000_000L;
            check(confirm.update(captureNs + 20_000_000L, shot.valid, true, captureNs, shot.residualDeg)
                    == (millis != 0), "distinct current-pose confirmations admit a moving shot");
        }
        check(!TurretCalibrationMovingShot.solveAtPose(20, 40, 20, 40, 0, 0,
                vx, vy, turnRate, flightSec, lookAheadSec).valid, "coincident goal and pivot is invalid");
        check(!TurretCalibrationMovingShot.solveAtPose(20, 40, Double.NaN, 0, 0, 0,
                vx, vy, turnRate, flightSec, lookAheadSec).valid, "invalid pivot position cannot solve");
        check(!TurretCalibrationMovingShot.solveAtPose(20, 40, 10, 0, 0, Double.NaN,
                vx, vy, turnRate, flightSec, lookAheadSec).valid, "invalid measured yaw cannot solve");
    }

    private static void checkSteeringBetweenCameraFrames() {
        long startNs = 2_000_000_000L;
        long initialCaptureNs = startNs + 80_000_000L;
        long lastCaptureNs = startNs + 120_000_000L;
        TurretCalibrationFieldGoal fieldGoal = new TurretCalibrationFieldGoal();
        fieldGoal.observe(startNs, 42, 0);
        fieldGoal.observe(startNs + 40_000_000L, 42, 0);
        fieldGoal.observe(initialCaptureNs, 42, 0);
        check(fieldGoal.hasGoal(), "consistent frames establish the field goal");
        check(fieldGoal.observe(lastCaptureNs, 42, 0), "another consistent frame refreshes the goal");
        TurretCalibrationMovingShot.Solution initialSteering = TurretCalibrationMovingShot.solveAtPose(
                fieldGoal.getXIn(), fieldGoal.getYIn(), 0, 0, 0, 0, 0, 0, 0, .52, .18);
        check(initialSteering.valid, "the cached goal has a valid initial steering solution");
        close(initialSteering.correctionDeg, 0, "a goal straight ahead initially needs no steering");

        TurretCalibrationMovingAim shotAim = new TurretCalibrationMovingAim();
        shotAim.update(initialCaptureNs, true, true, initialCaptureNs, 0);
        check(shotAim.update(lastCaptureNs, true, true, lastCaptureNs, 0),
                "the separate shot gate initially has fresh confirmed aim");
        check(!fieldGoal.observe(lastCaptureNs + 20_000_000L, 42, 8),
                "a sudden camera jump does not replace the field goal");
        close(fieldGoal.getXIn(), 42, "rejected detection preserves the anchored field X");
        close(fieldGoal.getYIn(), 0, "rejected detection preserves the anchored field Y");

        long steeringTimeNs = lastCaptureNs + 160_000_000L;
        TurretCalibrationMovingShot.Solution laterSteering = TurretCalibrationMovingShot.solveAtPose(
                fieldGoal.getXIn(), fieldGoal.getYIn(), 2, 5, .2, 0, 8, 12, .2, .52, .18);
        check(laterSteering.valid, "steering can use the anchored goal with only a new odometry sample");
        close(laterSteering.correctionDeg, Math.toDegrees(Math.atan2(-13.4, 34.4) - .236),
                "steering updates for chassis position, heading and lead without a new camera frame");
        check(fieldGoal.getLastAcceptedCaptureNs() == lastCaptureNs,
                "odometry updates and rejected detections cannot refresh camera capture time");
        check(!shotAim.update(steeringTimeNs, true, false, lastCaptureNs, 0),
                "a usable steering estimate cannot keep the shot gate ready after vision expires");
    }
}

