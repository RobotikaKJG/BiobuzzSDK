package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationPoseHistoryTest {
    private static int checks;

    public static void main(String[] args) {
        interpolationAndBranchCut();
        invalidSamplesBreakHistory();
        boundedHistory();
        System.out.println("Turret calibration pose history: " + checks + " checks passed");
    }

    private static void interpolationAndBranchCut() {
        TurretCalibrationPoseHistory history = new TurretCalibrationPoseHistory();
        absent(history, 0, "empty pose history");
        history.add(at(0), 4, -5, Math.toRadians(179));
        absent(history, -1, "never extrapolate into past");
        absent(history, 1, "never extrapolate into future");
        pose(history, 0, 4, -5, 179, "a capture can match a sample exactly");
        history.add(at(100), 8, 3, Math.toRadians(-179));
        pose(history, 25, 5, -3, 179.5, "interpolate position and the short angular arc");
        pose(history, 75, 7, 1, -179.5, "interpolate across the -180/180 boundary");
        pose(history, 100, 8, 3, -179, "return the latest exact sample");
        history.add(at(120), 9, 2, Math.toRadians(178));
        pose(history, 110, 8.5, 2.5, 179.5, "reverse across branch cut without a full turn");
    }

    private static void invalidSamplesBreakHistory() {
        TurretCalibrationPoseHistory history = new TurretCalibrationPoseHistory();
        history.add(at(0), 0, 0, 0);
        history.add(at(101), 2, 3, 0);
        absent(history, 100, "do not bridge a stale odometry gap");
        absent(history, 0, "stale gap discards old pose history");
        pose(history, 101, 2, 3, 0, "the next good pose starts a new history");
        history.add(at(110), 4, 5, 0);
        history.add(at(109), 8, 9, 0);
        absent(history, 108, "out-of-order timestamp starts a new history");
        absent(history, 110, "future samples are cleared on time reversal");
        history.add(at(110), 10, 11, Double.NaN);
        absent(history, 109, "nonfinite odometry clears all previous poses");
        absent(history, 110, "nonfinite odometry is not retained");
        history.add(at(121), 5, 7, 0);
        history.reset();
        absent(history, 121, "explicit reset clears motion history");
    }

    private static void boundedHistory() {
        TurretCalibrationPoseHistory history = new TurretCalibrationPoseHistory();
        for (int time = 0; time <= 600; time += 50) history.add(at(time), time, 0, 0);
        absent(history, 99, "samples older than 500 ms are dropped");
        pose(history, 100, 100, 0, 0, "the 500 ms edge is retained");
        history.reset();
        for (int time = 0; time < 50; time++) history.add(at(time), time, 0, 0);
        absent(history, 17, "sample count is bounded");
        pose(history, 18, 18, 0, 0, "32 newest samples remain");
    }

    private static void absent(TurretCalibrationPoseHistory history, long millis, String reason) {
        if (history.at(at(millis)) != null) throw new AssertionError(reason);
        checks++;
    }

    private static void pose(TurretCalibrationPoseHistory history, long millis, double x, double y,
                             double headingDeg, String reason) {
        TurretCalibrationPoseHistory.Sample sample = history.at(at(millis));
        if (sample == null || Math.abs(sample.x - x) > 1e-8 || Math.abs(sample.y - y) > 1e-8
                || Math.abs(Math.toDegrees(sample.headingRad) - headingDeg) > 1e-8) {
            throw new AssertionError(reason);
        }
        checks++;
    }

    private static long at(long millis) {
        return millis * 1_000_000L;
    }
}
