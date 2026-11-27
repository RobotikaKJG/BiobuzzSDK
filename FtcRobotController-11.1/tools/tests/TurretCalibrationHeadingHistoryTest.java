package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationHeadingHistoryTest {
    private static final long START_NS = 400_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        concurrentChassisAndTurretRotation();
        headingWrapAndNoise();
        rejectMissingStaleAndUnreliableData();
        System.out.println("Turret calibration heading history: " + checks + " checks passed");
    }

    private static void concurrentChassisAndTurretRotation() {
        TurretCalibrationHeadingHistory history = new TurretCalibrationHeadingHistory();
        for (int time = 0; time <= 120; time += 40) {
            double chassisDeg = 90 * time / 1000.0;
            double measuredRelativeDeg = 42 - chassisDeg;
            add(history, time, chassisDeg + measuredRelativeDeg);
        }
        angle(history, 170, 42, 1e-8, "turret counterrotation keeps world heading constant");
        history.reset();
        for (int time = 0; time <= 120; time += 40) add(history, time, 10 + 90 * time / 1000.0);
        angle(history, 170, 25.3, 1e-8, "actual rotation advances 4.5 degrees during camera latency");
        angle(history, 195, 27.55, 1e-8, "75 ms prediction boundary");
        unavailable(history, 196, "no long extrapolation");
    }

    private static void headingWrapAndNoise() {
        TurretCalibrationHeadingHistory history = new TurretCalibrationHeadingHistory();
        add(history, 0, 174);
        add(history, 40, 178.2);
        add(history, 80, -178.2);
        add(history, 120, -174);
        angle(history, 160, -170, 0.1, "small camera noise through the wrap does not reverse slope");
        history.reset();
        add(history, 0, -175);
        add(history, 40, -179);
        add(history, 80, 177);
        angle(history, 120, 173, 1e-8, "wrap while moving in the opposite direction");
    }

    private static void rejectMissingStaleAndUnreliableData() {
        TurretCalibrationHeadingHistory history = new TurretCalibrationHeadingHistory();
        unavailable(history, 0, "empty history");
        add(history, 0, 30);
        add(history, 35, 30);
        add(history, 35, 60);
        unavailable(history, 50, "duplicates do not count as new samples");
        add(history, 59, 30);
        unavailable(history, 59, "three distinct samples still need 60 ms");
        add(history, 60, 30);
        angle(history, 60, 30, 1e-8, "sufficient fresh coverage");
        unavailable(history, 58, "no backward estimate from future samples");
        add(history, 141, 30);
        unavailable(history, 141, "a large sample gap clears earlier coverage");
        add(history, 180, 30);
        add(history, 220, 30);
        angle(history, 250, 30, 1e-8, "fresh coverage can requalify");
        add(history, 219, 29);
        unavailable(history, 250, "out-of-order samples invalidate history");
        add(history, 260, Double.NaN);
        unavailable(history, 260, "nonfinite angle is not retained");
        add(history, 300, 0);
        add(history, 340, 30);
        add(history, 380, 60);
        unavailable(history, 400, "implausible turret heading rate fails closed");
        history.reset();
        add(history, 440, 20);
        add(history, 480, 25);
        add(history, 520, 20);
        unavailable(history, 540, "a fit that disagrees with measured angles is rejected");
    }

    private static void add(TurretCalibrationHeadingHistory history, long millis, double headingDeg) {
        history.add(at(millis), Math.toRadians(headingDeg));
    }

    private static void angle(TurretCalibrationHeadingHistory history, long millis, double expectedDeg,
                              double toleranceDeg, String message) {
        double actualDeg = Math.toDegrees(history.estimate(at(millis)));
        if (!Double.isFinite(actualDeg) || Math.abs(actualDeg - expectedDeg) > toleranceDeg) {
            throw new AssertionError(message + ": expected " + expectedDeg + ", got " + actualDeg);
        }
        checks++;
    }

    private static void unavailable(TurretCalibrationHeadingHistory history, long millis, String message) {
        if (!Double.isNaN(history.estimate(at(millis)))) throw new AssertionError(message);
        checks++;
    }

    private static long at(long millis) {
        return START_NS + millis * 1_000_000L;
    }
}
