package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationStillnessTest {
    private static int checks;

    public static void main(String[] args) {
        stationaryVibration();
        angularEntryAndRetention();
        sustainedMotionAndFastMotion();
        invalidAndStaleSamples();
        System.out.println("Turret calibration stillness: " + checks + " checks passed");
    }

    private static void angularEntryAndRetention() {
        TurretCalibrationStillness gate = new TurretCalibrationStillness();
        expect(gate, 0, true, 0, 0, 0.06, false, "initial sample does not establish stillness");
        expect(gate, 100, true, 0, 0, 0.06, false, "hold band cannot start a new shot");
        expect(gate, 200, true, 0, 0, 0, true, "quiet mean qualifies at the smaller threshold");
        expect(gate, 300, true, 0, 0, 0.06, true, "short angular jitter does not interrupt feeding");
        expect(gate, 400, true, 0, 0, 0.06, true, "filtered rate in the hold band retains readiness");
        expect(gate, 500, true, 0, 0, 0.12, false, "averaged rotation beyond the hold band drops readiness");
        expect(gate, 600, true, 0, 0, 0, false, "a single fresh calm sample does not inherit the hold band");
        expect(gate, 700, true, 0, 0, 0, true, "quiet mean can qualify again");
        expect(gate, 800, true, 0, 0, 0.06, true, "short jitter can retain the new readiness");
        expect(gate, 951, true, 0, 0, 0.06, false, "a sample gap clears readiness");
        expect(gate, 1051, true, 0, 0, 0.06, false, "the new window must pass the smaller threshold after a gap");
    }

    private static void stationaryVibration() {
        TurretCalibrationStillness gate = new TurretCalibrationStillness();
        expect(gate, 0, true, 0, 0, 0, false, "one sample does not establish stillness");
        expect(gate, 40, true, 0, 0.43, 0.09, false, "brief first sample does not qualify");
        expect(gate, 70, true, 0, -0.38, -0.08, false, "quiet coverage is still short");
        expect(gate, 100, true, 0, 0.4, 0.085, true, "signed samples permit stationary vibration");
        expect(gate, 140, true, 0, -0.43, -0.089, true, "a sign change keeps the average small");
        expect(gate, 155, true, 0, 0.47, 0.153, true, "brief recorded angular spike cannot interrupt stillness");
        expect(gate, 205, true, 0, -0.35, -0.074, true, "short transients do not reset qualification");
    }

    private static void sustainedMotionAndFastMotion() {
        TurretCalibrationStillness gate = new TurretCalibrationStillness();
        expect(gate, 0, true, 0, 0, 0, false, "start fresh");
        expect(gate, 100, true, 0, 0, 0, true, "quiet samples qualify");
        expect(gate, 125, true, 0, 0, 0.07, true, "a single short angular fluctuation is tolerated");
        expect(gate, 225, true, 0, 0, 0.07, true, "quiet history still dominates the average");
        expect(gate, 300, true, 0, 0, 0.12, false, "sustained rotation exceeds the hold threshold");
        expect(gate, 400, true, 0, 0, 0, false, "stopped sample cannot qualify while mean remains above entry");
        expect(gate, 425, true, -0.8, 0.8, 0, true, "brief angled translation is filtered");
        expect(gate, 525, true, -0.8, 0.8, 0, true, "signed components are averaged in time");
        expect(gate, 625, true, -0.8, 0.8, 0, false, "sustained diagonal motion cannot pass per-axis checks");

        expect(gate, 725, true, 0, 0, 0, true, "quiet average recovers");
        expect(gate, 726, true, 0, 0, -0.201, false, "fast raw rotation immediately rejects");
        expect(gate, 727, true, 0, 0, 0, false, "fast rotation clears the history");
        expect(gate, 827, true, 0, 0, 0, true, "fresh coverage can requalify");
        expect(gate, 828, true, 1.5, -1.5, 0, false, "fast raw diagonal translation immediately rejects");
    }

    private static void invalidAndStaleSamples() {
        TurretCalibrationStillness gate = new TurretCalibrationStillness();
        expect(gate, 0, true, 0, 0, 0, false, "start fresh");
        expect(gate, 100, true, 0, 0, 0, true, "history qualifies");
        expect(gate, 101, false, 0, 0, 0, false, "chassis control input immediately clears readiness");
        expect(gate, 201, true, 0, 0, 0, false, "eligible again with no inherited history");
        expect(gate, 301, true, 0, 0, 0, true, "fresh samples qualify");
        expect(gate, 452, true, 0, 0, 0, false, "gap greater than 150 ms clears readiness");
        expect(gate, 552, true, 0, 0, 0, true, "coverage requalifies after a gap");
        expect(gate, 553, true, Double.NaN, 0, 0, false, "invalid odometry immediately stops feeding");
        expect(gate, 554, true, 0, 0, 0, false, "invalid odometry clears history");
        expect(gate, 654, true, 0, 0, 0, true, "new valid history establishes stillness");
        expect(gate, 653, true, 0, 0, 0, false, "out-of-order samples cannot carry readiness");
    }

    private static void expect(TurretCalibrationStillness gate, long millis, boolean eligible,
                               double vx, double vy, double omega, boolean expected, String reason) {
        boolean actual = gate.update(millis * 1_000_000L, eligible, vx, vy, omega);
        if (actual != expected) throw new AssertionError(reason + ": expected " + expected + ", got " + actual);
        checks++;
    }
}
