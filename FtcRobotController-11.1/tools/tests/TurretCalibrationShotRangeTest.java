package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

import static org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationShotRange.Status.*;

public final class TurretCalibrationShotRangeTest {
    private static final double RPM = 3170;
    private static final double GOAL_HEIGHT_CM = 151;
    private static final long BASE_NS = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        stationaryBounds();
        stationaryFreshness();
        movingBounds();
        System.out.println("Turret calibration shot range: " + checks + " checks passed");
    }

    private static void stationaryBounds() {
        TurretCalibrationShotRange range = new TurretCalibrationShotRange();
        observe(range, 0, 78, GOAL_HEIGHT_CM);
        expectStatus(range, 0, 0, false, RPM, READY, "provisional close cutoff is inclusive");
        observe(range, 20, 77.99, GOAL_HEIGHT_CM);
        expectStatus(range, 20, 0, true, RPM, TOO_CLOSE, "a new too-close reading overrides held aim");
        observe(range, 40, 90, GOAL_HEIGHT_CM);
        expectStatus(range, 40, 0, false, RPM, READY, "inside the calibrated range");
        observe(range, 60, 112, GOAL_HEIGHT_CM);
        expectStatus(range, 60, 0, false, RPM, READY, "far cutoff is inclusive");
        observe(range, 80, 112.01, GOAL_HEIGHT_CM);
        expectStatus(range, 80, 0, false, RPM, TOO_FAR, "past the far cutoff");
        observe(range, 100, 100, 146.99);
        expectStatus(range, 100, 0, false, RPM, WRONG_GOAL_HEIGHT, "wrong opening height");
        observe(range, 120, 100, GOAL_HEIGHT_CM);
        expectStatus(range, 120, 0, false, 3195, WRONG_RPM, "another RPM needs its own calibration");
        observe(range, 140, Double.NaN, GOAL_HEIGHT_CM);
        expectStatus(range, 140, 0, false, RPM, WAITING_FOR_RANGE, "invalid range clears feeding permission");
    }

    private static void stationaryFreshness() {
        TurretCalibrationShotRange range = new TurretCalibrationShotRange();
        observe(range, 20, 100, GOAL_HEIGHT_CM);
        expectStatus(range, 19, 0, false, RPM, WAITING_FOR_RANGE, "future capture cannot feed");
        expectStatus(range, 20, 21, false, RPM, WAITING_FOR_RANGE, "capture before settling cannot feed");
        range.observeStationary(true, false, true, at(170), 100 / 2.54, GOAL_HEIGHT_CM / 2.54);
        expectStatus(range, 170, 0, false, RPM, READY, "freshness boundary is inclusive");
        expectStatus(range, 171, 0, false, RPM, WAITING_FOR_RANGE, "duplicate frame cannot extend freshness");
        range.observeStationary(true, true, false, at(180), 100 / 2.54, GOAL_HEIGHT_CM / 2.54);
        expectStatus(range, 370, 0, true, RPM, READY, "recent range can support a paired row hold");
        expectStatus(range, 371, 0, true, RPM, WAITING_FOR_RANGE, "row hold cannot extend range indefinitely");
        observe(range, 380, 100, GOAL_HEIGHT_CM);
        range.observeStationary(false, false, false, at(400), 100 / 2.54, GOAL_HEIGHT_CM / 2.54);
        expectStatus(range, 400, 0, true, RPM, WAITING_FOR_RANGE, "moving clears the stationary measurement");
    }

    private static void movingBounds() {
        double height = GOAL_HEIGHT_CM / 2.54;
        check(!TurretCalibrationShotRange.allowsMoving(78 / 2.54, height), "near shot lacks moving flight timing");
        check(!TurretCalibrationShotRange.allowsMoving(103.99 / 2.54, height), "below moving range");
        check(TurretCalibrationShotRange.allowsMoving(104 / 2.54, height), "moving lower bound");
        check(TurretCalibrationShotRange.allowsMoving(114 / 2.54, height), "moving upper bound");
        check(!TurretCalibrationShotRange.allowsMoving(114.01 / 2.54, height), "above moving range");
        check(!TurretCalibrationShotRange.allowsMoving(109 / 2.54, Double.NaN), "unavailable moving height");
    }

    private static void observe(TurretCalibrationShotRange range, long millis, double rangeCm, double heightCm) {
        range.observeStationary(true, true, true, at(millis), rangeCm / 2.54, heightCm / 2.54);
    }

    private static void expectStatus(TurretCalibrationShotRange range, long millis, long earliestMillis,
                                     boolean rowHold, double rpm, TurretCalibrationShotRange.Status expected,
                                     String message) {
        TurretCalibrationShotRange.Status status = range.stationaryStatus(at(millis), at(earliestMillis), rowHold, rpm);
        check(status == expected, message + ": expected " + expected + ", got " + status);
    }

    private static long at(long millis) {
        return BASE_NS + millis * 1_000_000L;
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
        checks++;
    }
}
