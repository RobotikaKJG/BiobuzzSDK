package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationMovingAimTest {
    private static int checks;

    public static void main(String[] args) {
        distinctCapturesAndHysteresis();
        noStaleOrInvalidAim();
        System.out.println("Turret calibration moving aim: " + checks + " checks passed");
    }

    private static void distinctCapturesAndHysteresis() {
        TurretCalibrationMovingAim gate = new TurretCalibrationMovingAim();
        expect(gate, 50, true, true, 10, 0.4, false, "one observation cannot qualify");
        expect(gate, 56, true, true, 10, 0.4, false, "duplicate capture cannot qualify when labeled new");
        expect(gate, 65, true, true, 24, -1.0, false, "captures less than 25 ms apart cannot qualify");
        expect(gate, 75, true, false, 35, 0.4, false, "rechecking does not establish a new capture");
        expect(gate, 76, true, true, 35, -1.0, true, "distinct in-band captures establish a lock");
        expect(gate, 100, true, true, 60, 1.5, true, "qualified aim tolerates small movement");
        expect(gate, 102, true, false, 61, -1.5, true, "before-feed check retains a valid lock");
        expect(gate, 103, true, false, 62, -1.501, false, "before-feed residual can immediately drop a lock");
        expect(gate, 106, true, true, 64, 0.2, false, "loss of readiness discards the old qualification");
        expect(gate, 140, true, true, 96, 1.1, false, "the holding band cannot qualify new aim");
        expect(gate, 150, true, true, 105, 0.5, false, "outlier restarts qualifying coverage");
        expect(gate, 175, true, true, 130, 0.5, true, "full fresh coverage requalifies");
        expect(gate, 176, true, true, 131, 1.51, false, "valid outlier drops aim immediately");
    }

    private static void noStaleOrInvalidAim() {
        TurretCalibrationMovingAim gate = new TurretCalibrationMovingAim();
        expect(gate, 25, true, true, 0, 0, false, "begin observing aim");
        expect(gate, 50, true, true, 25, 0, true, "qualify after 25 ms");
        expect(gate, 175, true, false, 174, 0, true, "age is based on the original capture");
        expect(gate, 176, true, false, 175, 0, false, "duplicate calls cannot extend freshness");
        expect(gate, 180, true, true, 140, 0, false, "after staleness one new frame cannot qualify");
        expect(gate, 205, true, true, 165, 0, true, "new window qualifies again");
        expect(gate, 206, false, false, 165, 0, false, "invalid odometry or target blocks feed");
        expect(gate, 230, true, true, 190, 0, false, "no history is carried across invalid admission");
        expect(gate, 255, true, true, 215, 0, true, "fresh captures rebuild history");
        expect(gate, 256, true, true, 214, 0, false, "out-of-order frame invalidates history");
        expect(gate, 257, true, true, 258, 0, false, "future capture cannot start qualifying");
        expect(gate, 259, true, true, 109, 0, false, "an older but fresh frame may be the first");
        expect(gate, 260, true, true, 219, 1.45, false, "after expiry the hold-band frame cannot reopen a lock");
        expect(gate, 270, true, true, 230, 0, false, "start a fresh window");
        expect(gate, 295, true, true, 255, 0, true, "new good frames qualify after expiry");
        expect(gate, 296, true, false, 255, Double.NaN, false, "missing residual fails the before-feed check");
        expect(gate, 320, true, true, 280, 0, false, "begin another window");
        expect(gate, 345, true, true, 305, 0, true, "qualify again");
        gate.reset();
        expect(gate, 346, true, false, 305, 0, false, "explicit turret reset clears the lock");
        expect(gate, 361, true, true, 351, 0, false, "begin with a fresh candidate");
        expect(gate, 370, true, true, 365, 0, false, "first and second candidates are too close");
        expect(gate, 503, true, true, 380, 0, false, "expired first capture cannot establish 25 ms coverage");
        expect(gate, 505, true, true, 391, 0, true, "two still-fresh captures can now qualify");
    }

    private static void expect(TurretCalibrationMovingAim gate, long millis, boolean admissible,
                               boolean newFrame, long captureMs, double residual, boolean expected,
                               String reason) {
        boolean actual = gate.update(millis * 1_000_000L, admissible, newFrame, captureMs * 1_000_000L, residual);
        if (actual != expected) throw new AssertionError(reason + ": expected " + expected + ", got " + actual);
        checks++;
    }
}
