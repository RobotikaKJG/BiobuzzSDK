package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationTrackingTest {
    private static final long START_NS = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        TurretCalibrationTracking tracking = new TurretCalibrationTracking();
        unavailable(observe(tracking, 0, 0, Double.NaN, 5), "slewing cannot seed a world row");
        unavailable(observe(tracking, 20, 0, 10, 5), "one settled frame is insufficient");
        unavailable(observe(tracking, 40, 0, 10, 5), "two settled frames are insufficient");
        unavailable(observe(tracking, 40, 0, 10, 5), "duplicate cannot qualify");
        degrees(observe(tracking, 60, 0, 10, 5), 10, "three settled captures qualify");
        degrees(observe(tracking, 80, 20, Double.NaN, -32), 27, "relative angle follows chassis turn and turret motion");
        degrees(observe(tracking, 100, 23, Double.NaN, 18), -26, "negative turret angle remains signed");
        degrees(observe(tracking, 120, 25, -25, 15), -25, "settled confirmation does not need reanchoring");
        degrees(observe(tracking, 130, 25, -26.2, 15), -25, "anchor preserves observed yaw across servo hysteresis");
        degrees(observe(tracking, 431, 25, Double.NaN, 15), -25, "a new moving frame uses the fixed row after a gap");
        degrees(observe(tracking, 440, 25, -25, 15), -25, "settled frame confirms the row after the gap");
        degrees(observe(tracking, 460, 25, -25, 15), -25, "the prior row remains valid");
        degrees(observe(tracking, 480, 25, -25, 15), -25, "the reference does not jump after reappearance");

        tracking.reset();
        unavailable(observe(tracking, 500, 179, 10, -10), "row near angular wrap can seed");
        unavailable(observe(tracking, 520, -179, 10, -10), "increasing signed angle wraps");
        degrees(observe(tracking, 540, 180, 10, -10), 10, "mean of wrap boundary samples stays near 180");
        degrees(observe(tracking, 560, -177, Double.NaN, -19), 16, "wrapped field heading reconstructs relative angle");
        unavailable(observe(tracking, 580, 0, Double.NaN, 0), "implausible inferred turret travel invalidates the lock");
        unavailable(observe(tracking, 600, 0, Double.NaN, 163), "lost anchor cannot be revived by motion");

        tracking.reset();
        unavailable(observe(tracking, 620, 0, 0, 20), "first inconsistent run starts");
        unavailable(observe(tracking, 640, 0, 0, 24), "inconsistent candidate restarts the run");
        unavailable(observe(tracking, 660, 0, 0, 24), "old sample is not blended");
        degrees(observe(tracking, 680, 0, 0, 24), 0, "replacement row establishes a new anchor");
        unavailable(observe(tracking, 700, 0, 0, 34), "large settled mismatch invalidates old anchor");
        unavailable(observe(tracking, 720, 0, 0, 34), "requires independent accepted rows after mismatch");
        degrees(observe(tracking, 740, 0, 0, 34), 0, "settled observation reanchors moved field row");
        unavailable(observe(tracking, 760, 0, 0, Double.NaN), "invalid row resets the state");
        unavailable(observe(tracking, 780, 0, Double.NaN, 34), "invalid row cannot leave moving aim permitted");

        tracking.reset();
        unavailable(observe(tracking, 800, 0, 0, 30), "first capture of long seed");
        unavailable(observe(tracking, 930, 0, 0, 30), "second capture of long seed");
        unavailable(observe(tracking, 1060, 0, 0, 30), "anchoring samples must fit the time window");
        unavailable(observe(tracking, 1080, 0, 0, 30), "second recent capture");
        degrees(observe(tracking, 1100, 0, 0, 30), 0, "three closely spaced captures qualify");
        unavailable(observe(tracking, 1090, 0, Double.NaN, 30), "backwards capture resets the anchor");
        unavailable(observe(tracking, 1120, 0, Double.POSITIVE_INFINITY, 30), "invalid nominal turret yaw is rejected");

        unavailable(observe(tracking, 1140, 0, 0, 18.75), "first noisy settled capture");
        unavailable(observe(tracking, 1160, 0, 0, 21.25), "accepts up to 2.5 degrees of steady row noise");
        degrees(observe(tracking, 1180, 0, 0, 20.25), -1.0 / 6, "anchor mean reduces measurement noise");
        System.out.println("Turret calibration tracking: " + checks + " checks passed");
    }

    private static double observe(TurretCalibrationTracking tracking, long elapsedMs,
                                  double chassisDeg, double settledDeg, double rowAxisDeg) {
        return tracking.observe(START_NS + elapsedMs * 1_000_000L, Math.toRadians(chassisDeg),
                Math.toRadians(settledDeg), rowAxisDeg);
    }

    private static void unavailable(double radians, String reason) {
        check(Double.isNaN(radians), reason);
    }

    private static void degrees(double radians, double expectedDeg, String reason) {
        check(Math.abs(Math.toDegrees(radians) - expectedDeg) < 1e-9, reason);
    }

    private static void check(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
        checks++;
    }
}
