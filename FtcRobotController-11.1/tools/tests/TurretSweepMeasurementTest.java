import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretSweepMeasurement;

/** Synthetic observed camera bearings; this does not establish physical turret calibration. */
public final class TurretSweepMeasurementTest {
    private static final long BASE = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        TurretSweepMeasurement measured = trajectory(20, 10, 0.2, 0.02, false);
        TurretSweepMeasurement.Result result = measured.finish(at(2));
        valid(result, "known 10-degree motion");
        near(result.observedTravelDeg, 10, 1e-8, "camera-observed travel");
        near(result.degreesPerServoUnit, 500, 1e-8, "angle mapping");
        near(result.timeTo95Sec, 0.675, 1e-8, "response includes command lag");
        near(result.effectiveDegreesPerSec, 9.5 / .675, 1e-8, "effective rate uses observed 95% travel");
        near(result.finalSpreadDeg, 0, 1e-8, "quiet final window");

        result = trajectory(20, 5, .1, .01, false).finish(at(2));
        valid(result, "known 5-degree motion");
        near(result.observedTravelDeg, 5, 1e-8, "smaller travel");
        near(result.degreesPerServoUnit, 500, 1e-8, "smaller step mapping");

        result = trajectory(20, -10, .2, .02, false).finish(at(2));
        valid(result, "opposite physical direction");
        near(result.degreesPerServoUnit, -500, 1e-8, "negative slope exposes wrong servo direction");
        check(result.effectiveDegreesPerSec > 0, "speed remains positive");

        result = trajectory(-179, 10, .2, .02, false).finish(at(2));
        valid(result, "bearing crosses -180/180");
        near(result.observedTravelDeg, 10, 1e-8, "wrap does not create 350-degree motion");

        TurretSweepMeasurement overshoot = new TurretSweepMeasurement();
        overshoot.start(BASE, 20, .5, .52);
        for (int i = 1; i <= 40; i++) {
            double t = i * .05;
            double travel = t <= .4 ? t * 30 : t <= .7 ? 12
                    : t < .9 ? 12 - (t - .7) * 10 : 10;
            overshoot.add(at(t), 20 - travel);
        }
        result = overshoot.finish(at(2));
        valid(result, "overshoot settles later");
        check(result.timeTo95Sec > .8, "settling is final band entry, not first crossing");

        invalid(trajectory(20, 10, .2, .02, true).finish(at(2)), "noisy final poses");
        invalid(measured.finish(at(2.2)), "stale final sample");
        invalid(measured.finish(at(1.9)), "finish before newest sample");

        TurretSweepMeasurement shortRun = new TurretSweepMeasurement();
        shortRun.start(BASE, 20, .5, .52);
        shortRun.add(at(.1), 10);
        shortRun.add(at(.2), 10);
        invalid(shortRun.finish(at(.2)), "insufficient quiet coverage");

        TurretSweepMeasurement sparse = new TurretSweepMeasurement();
        sparse.start(BASE, 20, .5, .52);
        for (int i = 1; i <= 8; i++) sparse.add(at(i * .2), 10);
        invalid(sparse.finish(at(1.6)), "insufficient final sample count");

        TurretSweepMeasurement noMotion = new TurretSweepMeasurement();
        noMotion.start(BASE, 20, .5, .52);
        for (int i = 1; i <= 30; i++) noMotion.add(at(i * .05), 20);
        invalid(noMotion.finish(at(1.5)), "command without observed movement");

        TurretSweepMeasurement bad = new TurretSweepMeasurement();
        invalid(bad.finish(BASE), "not started");
        bad.start(BASE, Double.NaN, .5, .52);
        invalid(bad.finish(BASE), "invalid baseline");
        bad.start(BASE, 20, .5, .5);
        invalid(bad.finish(BASE), "identical commands");
        bad.start(BASE, 20, .5, Double.POSITIVE_INFINITY);
        invalid(bad.finish(BASE), "nonfinite command");
        bad.start(BASE, 20, .5, .52);
        bad.add(at(.05), Double.NaN);
        invalid(bad.finish(at(.05)), "nonfinite camera bearing");
        bad.start(BASE, 20, .5, .52);
        bad.add(BASE, 19);
        invalid(bad.finish(BASE), "duplicate frame timestamp");
        bad.start(BASE, 20, .5, .52);
        bad.add(BASE - 1, 19);
        invalid(bad.finish(BASE), "backward timestamp");
        bad.start(BASE, 20, .5, .52);
        bad.add(at(.3), 10);
        invalid(bad.finish(at(.3)), "unobserved movement gap");
        bad.start(BASE, 20, .5, .52);
        bad.add(at(.05), -100);
        invalid(bad.finish(at(.05)), "impossible small-step camera jump");
        bad.start(BASE, Double.MAX_VALUE, .5, .52);
        bad.add(at(.05), -Double.MAX_VALUE);
        invalid(bad.finish(at(.05)), "finite inputs whose difference overflows");

        // A new deliberate trial must clear a rejected trial's state.
        bad.start(BASE, 20, .5, .52);
        for (int i = 1; i <= 40; i++) {
            bad.add(at(i * .05), 20 - Math.min(10, i * .5));
        }
        valid(bad.finish(at(2)), "restarting clears invalid trial");
        quietBaselineChecks();
        System.out.println("Turret sweep measurement: " + checks + " checks passed");
    }

    private static void quietBaselineChecks() {
        TurretSweepMeasurement.QuietBaseline baseline = new TurretSweepMeasurement.QuietBaseline();
        check(Double.isNaN(baseline.stableMean(BASE)), "empty baseline is unknown");
        for (int i = 0; i < 8; i++) baseline.add(at(i * .05), 20);
        check(Double.isNaN(baseline.stableMean(at(.35))), "baseline needs full 0.4-second coverage");
        baseline.add(at(.4), 20);
        near(baseline.stableMean(at(.4)), 20, 1e-8, "fresh stationary bearing establishes baseline");
        near(baseline.stableMean(at(.55)), 20, 1e-8, "150ms age boundary is accepted");
        check(Double.isNaN(baseline.stableMean(at(.550001))), "stale baseline is unknown");
        check(Double.isNaN(baseline.stableMean(at(.39))), "future capture cannot prove baseline");
        baseline.reset();
        check(Double.isNaN(baseline.stableMean(at(.4))), "explicit reset invalidates baseline");

        for (int i = 0; i <= 10; i++) {
            baseline.add(at(i * .05), i % 2 == 0 ? 179.8 : -179.8);
        }
        double mean = baseline.stableMean(at(.5));
        check(Double.isFinite(mean) && Math.abs(Math.abs(mean) - 180) < .1,
                "angular mean handles the 180-degree boundary");

        baseline.reset();
        for (int i = 0; i <= 10; i++) baseline.add(at(i * .05), i * .3);
        check(Double.isNaN(baseline.stableMean(at(.5))), "observed angular drift prevents baseline");
        // Old moving observations expire, so the same collector can prove later rest.
        for (int i = 11; i <= 25; i++) baseline.add(at(i * .05), 3);
        near(baseline.stableMean(at(1.25)), 3, 1e-8, "rolling history resettles after movement");

        baseline.reset();
        for (int i = 0; i <= 10; i++) {
            baseline.add(at(i * .05), i % 2 == 0 ? 19.4 : 20.6);
        }
        check(Double.isNaN(baseline.stableMean(at(.5))), "excess camera noise prevents baseline");

        baseline.reset();
        for (int i = 0; i <= 4; i++) baseline.add(at(i * .1), 20);
        check(Double.isNaN(baseline.stableMean(at(.4))), "coverage alone without six frames is insufficient");
        baseline.add(at(.5), 20);
        near(baseline.stableMean(at(.5)), 20, 1e-8, "six frames over sufficient coverage are accepted");
        baseline.add(at(.5), 20);
        check(Double.isNaN(baseline.stableMean(at(.5))), "duplicate capture resets quiet proof");

        for (int i = 11; i <= 20; i++) baseline.add(at(i * .05), 20);
        near(baseline.stableMean(at(1)), 20, 1e-8, "fresh frames restore reset proof");
        baseline.add(at(.9), 20);
        check(Double.isNaN(baseline.stableMean(at(1))), "out-of-order capture resets proof");

        for (int i = 21; i <= 30; i++) baseline.add(at(i * .05), 20);
        near(baseline.stableMean(at(1.5)), 20, 1e-8, "restart after out-of-order capture");
        baseline.add(at(1.6), Double.NaN);
        check(Double.isNaN(baseline.stableMean(at(1.6))), "invalid angle resets proof");

        for (int i = 33; i <= 42; i++) baseline.add(at(i * .05), 20);
        near(baseline.stableMean(at(2.1)), 20, 1e-8, "restart after invalid angle");
        baseline.add(at(2.3), 20);
        check(Double.isNaN(baseline.stableMean(at(2.3))), "long unobserved gap restarts coverage");
        for (int i = 47; i <= 56; i++) baseline.add(at(i * .05), 20);
        near(baseline.stableMean(at(2.8)), 20, 1e-8, "fresh coverage after gap restores proof");
    }

    private static TurretSweepMeasurement trajectory(double baseline, double travel,
            double lag, double servoDelta, boolean noisy) {
        TurretSweepMeasurement m = new TurretSweepMeasurement();
        m.start(BASE, baseline, .5, .5 + servoDelta);
        for (int i = 1; i <= 40; i++) {
            double t = i * .05;
            double angle = Math.copySign(Math.min(Math.abs(travel), Math.max(0, t - lag) * 20), travel);
            if (noisy && t > 1) angle += i % 2 == 0 ? .8 : -.8;
            m.add(at(t), wrap(baseline - angle));
        }
        return m;
    }

    private static long at(double seconds) {
        return BASE + Math.round(seconds * 1e9);
    }

    private static double wrap(double angle) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)), Math.cos(Math.toRadians(angle))));
    }

    private static void valid(TurretSweepMeasurement.Result result, String label) {
        check(result.valid, label + ": " + result.status);
    }

    private static void invalid(TurretSweepMeasurement.Result result, String label) {
        check(!result.valid, label);
        check(Double.isNaN(result.effectiveDegreesPerSec), label + " does not expose a usable rate");
    }

    private static void near(double actual, double expected, double tolerance, String label) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) <= tolerance,
                label + ": " + actual + " != " + expected);
    }

    private static void check(boolean condition, String label) {
        checks++;
        if (!condition) throw new AssertionError(label);
    }
}
