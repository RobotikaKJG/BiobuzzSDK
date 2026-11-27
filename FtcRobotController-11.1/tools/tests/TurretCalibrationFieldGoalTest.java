package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationFieldGoalTest {
    private static final long BASE_NS = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        acquisitionAndOutliers();
        gradualRecovery();
        System.out.println("Turret calibration field goal: " + checks + " checks passed");
    }

    private static void acquisitionAndOutliers() {
        TurretCalibrationFieldGoal goal = new TurretCalibrationFieldGoal();
        check(!goal.hasGoal() && goal.getLastAcceptedCaptureNs() == 0, "empty start");
        check(!observe(goal, 0, 70, 20), "an isolated candidate cannot acquire");
        check(!observe(goal, 20, 71, 20), "two agreeing candidates cannot acquire");
        check(!observe(goal, 20, 71, 20), "duplicate timestamp cannot acquire");
        check(!observe(goal, 40, 74, 20), "agreement with one candidate cannot hide a wider spread");
        check(!observe(goal, 60, 74, 21), "inconsistent candidate starts a new consensus");
        check(observe(goal, 80, 74, 20), "three mutually agreeing candidates acquire");
        near(goal.getXIn(), 74, "acquired X");
        near(goal.getYIn(), 20 + 1.0 / 3, "acquired Y");
        check(goal.getLastAcceptedCaptureNs() == at(80), "initial camera timestamp");

        check(!observe(goal, 100, 100, 50), "isolated outlier is not accepted");
        near(goal.getXIn(), 74, "isolated outlier cannot move the field goal");
        check(!observe(goal, 120, 74, 20), "a return after an outlier starts a new consensus");
        check(!observe(goal, 115, 74, 20), "out-of-order sample is ignored");
        check(!observe(goal, 140, 74, 20), "out-of-order frame cannot count toward the minimum");
        check(observe(goal, 160, 74, 20), "new local agreement refreshes visibility");
        check(goal.getLastAcceptedCaptureNs() == at(160), "new acceptance timestamp");
        check(!observe(goal, 400, 74, 20), "long frame gap starts a new consensus");
        check(goal.hasGoal() && goal.getLastAcceptedCaptureNs() == at(160),
                "dropout preserves steering coordinates without refreshing vision");
        check(!observe(goal, 420, Double.NaN, 20), "invalid observations do not establish consensus");
        check(!observe(goal, 440, 74, 20) && !observe(goal, 460, 74, 20),
                "invalid sample broke the pending run");
        check(observe(goal, 480, 74, 20), "valid consecutive observations recover vision");
        goal.reset();
        check(!goal.hasGoal() && goal.getLastAcceptedCaptureNs() == 0
                && Double.isNaN(goal.getXIn()), "reset clears the steering target and timestamp");
    }

    private static void gradualRecovery() {
        TurretCalibrationFieldGoal goal = new TurretCalibrationFieldGoal();
        observe(goal, 0, 0, 0);
        observe(goal, 20, 0, 0);
        check(observe(goal, 40, 0, 0), "reference established before odometry drift");

        for (int millis = 60; millis <= 140; millis += 20) {
            check(!observe(goal, millis, 9, 12), "far recovery requires six consistent frames");
            near(goal.getXIn(), 0, "far samples cannot move the track without full consensus");
        }
        check(!observe(goal, 160, 9, 12), "far recovery does not refresh the camera feed timestamp");
        near(Math.hypot(goal.getXIn(), goal.getYIn()), 0.16, "first far recovery nudge is rate limited");
        check(goal.getLastAcceptedCaptureNs() == at(40), "old camera timestamp while recovering");
        double previousX = goal.getXIn();
        double previousY = goal.getYIn();
        check(!observe(goal, 260, 9, 12), "continued distant recovery remains feed gated");
        near(Math.hypot(goal.getXIn() - previousX, goal.getYIn() - previousY), 0.25,
                "longer inter-frame gap cannot exceed the absolute per-frame nudge");
        boolean recovered = false;
        for (int millis = 280; millis <= 2280; millis += 20) {
            recovered |= observe(goal, millis, 9, 12);
        }
        check(recovered && goal.getLastAcceptedCaptureNs() == at(2280),
                "sustained agreement catches up and again refreshes visibility");
        check(Math.hypot(goal.getXIn() - 9, goal.getYIn() - 12) < 0.1,
                "nudges converge to the new fixed reference");
    }

    private static boolean observe(TurretCalibrationFieldGoal goal, int millis, double x, double y) {
        return goal.observe(at(millis), x, y);
    }

    private static long at(int millis) {
        return BASE_NS + millis * 1_000_000L;
    }

    private static void near(double actual, double expected, String reason) {
        check(Math.abs(actual - expected) < 1e-9, reason + ", expected " + expected + ", got " + actual);
    }

    private static void check(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
        checks++;
    }
}
