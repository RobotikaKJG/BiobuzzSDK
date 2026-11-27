package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationRpmTrimTest {
    private static final double TARGET = 3170;
    private static int checks;

    public static void main(String[] args) {
        startsColdAtMeasuredCommand();
        correctsSteadySpeedError();
        preservesTrimOnlyWithinTheSameRun();
        boundsTheCommand();
        qualifiesAndRetainsTheSettledCommand();
        System.out.println("Turret calibration RPM trim: " + checks + " checks passed");
    }

    private static void startsColdAtMeasuredCommand() {
        TurretCalibrationRpmTrim trim = new TurretCalibrationRpmTrim();
        expect(trim.update(at(0), true, false, TARGET, 0, -0.0), 3200,
                "cold 3170 RPM shot starts from the measured command");
        expect(trim.update(at(100), true, false, TARGET, 200, 210), 3200,
                "startup retains the measured command during acceleration");
        expect(trim.update(at(200), false, false, TARGET, 500, 510), TARGET,
                "leaving auto clears the startup trim");
        expect(trim.update(at(300), true, false, TARGET, 3171.4, 3171.4), TARGET,
                "already warm takeover does not raise the command");
        expect(trim.update(at(400), true, false, 3150, 0, 0), 3150,
                "other setpoints need their own measured bias");
        expect(trim.update(at(500), true, false, TARGET, Double.NaN, 0), TARGET,
                "missing RPM cannot establish a cold start");
    }

    private static void correctsSteadySpeedError() {
        TurretCalibrationRpmTrim trim = new TurretCalibrationRpmTrim();
        double command = TARGET;
        for (long ms = 0; ms <= 1950; ms += 50) {
            command = trim.update(at(ms), true, false, TARGET, 3087, 3081);
            expect(command, TARGET, "spinup does not adjust command");
        }
        for (long ms = 2000; ms <= 5000; ms += 50) {
            double reading = command - 87;
            command = trim.update(at(ms), true, false, TARGET, reading - 5, reading + 5);
        }
        expect(command, TARGET + 75, "bounded trim corrects the observed steady bias");
        expect(trim.update(at(5050), true, true, TARGET, 3040, 3040), command,
                "feeding freezes trim");
        for (long ms = 5100; ms <= 5600; ms += 50) {
            expect(trim.update(at(ms), true, false, TARGET, 2700, 3150), command,
                    "a single slow encoder cannot wind up trim");
        }
        expect(trim.update(at(5700), true, false, TARGET, Double.NaN, 3150), command,
                "missing encoder cannot advance trim");
        expect(trim.update(at(6000), true, false, TARGET, 3100, 3100), command,
                "long sample gap cannot qualify a correction");
        expect(trim.update(at(6050), true, false, TARGET, 3100, 3100), command,
                "fresh sample window begins after the gap");
    }

    private static void preservesTrimOnlyWithinTheSameRun() {
        TurretCalibrationRpmTrim trim = new TurretCalibrationRpmTrim();
        double command = TARGET;
        for (long ms = 0; ms <= 3000; ms += 50) {
            command = trim.update(at(ms), true, false, TARGET, 3100, 3100);
        }
        expect(command, TARGET + 60, "continuous slow measurements build a trim");
        expect(trim.update(at(2999), true, false, TARGET, 3100, 3100), TARGET,
                "backward clock discards prior trim");
        expect(trim.update(at(3100), true, false, 3200, 3100, 3100), 3200,
                "different speed begins an independent spinup");
        expect(trim.update(at(3150), false, false, 3200, 3100, 3100), 3200,
                "disabling compensation returns the untrimmed target");
        expect(trim.update(at(3200), true, false, Double.NaN, 3100, 3100), 0,
                "nonfinite setting produces no command");
    }

    private static void boundsTheCommand() {
        TurretCalibrationRpmTrim trim = new TurretCalibrationRpmTrim();
        double command = TARGET;
        for (long ms = 0; ms <= 8000; ms += 50) {
            command = trim.update(at(ms), true, false, TARGET, 3000, 3000);
        }
        expect(command, TARGET + 150, "persistent offset cannot exceed the trim cap");
        for (long ms = 8050; ms <= 13000; ms += 50) {
            command = trim.update(at(ms), true, false, 5970, 5700, 5700);
        }
        expect(command, 6000, "near maximum speed the corrected command is capped");
        expect(trim.update(at(13050), true, false, -100, 0, 0), 0,
                "negative setting produces no command");
        expect(trim.update(at(13100), false, false, 6100, 0, 0), 6000,
                "disabled trim still respects the command ceiling");
    }

    private static void qualifiesAndRetainsTheSettledCommand() {
        TurretCalibrationRpmTrim trim = new TurretCalibrationRpmTrim();
        for (long ms = 0; ms <= 2400; ms += 50) {
            trim.update(at(ms), true, false, TARGET, TARGET - 15, TARGET + 15);
        }
        expectSettled(trim, false, "one full window does not qualify compensation");
        trim.update(at(2450), true, false, TARGET, TARGET, TARGET);
        expectSettled(trim, true, "two consecutive good windows qualify compensation");
        for (long ms = 2500; ms <= 2700; ms += 50) {
            expect(trim.update(at(ms), true, false, TARGET, TARGET - 30, TARGET - 30), TARGET,
                    "small steady changes do not move a settled command");
        }
        expectSettled(trim, true, "slightly wider hold band retains settled command");
        trim.update(at(2750), true, true, TARGET, TARGET - 300, TARGET - 300);
        expectSettled(trim, true, "a loaded speed dip does not change qualified trim");
        trim.update(at(2800), true, true, TARGET, Double.NaN, TARGET);
        expectSettled(trim, false, "invalid measurement clears trim qualification while feeding");
        for (long ms = 2850; ms <= 3300; ms += 50) {
            trim.update(at(ms), true, false, TARGET, TARGET, TARGET);
        }
        expectSettled(trim, true, "unloaded speed can qualify again");
        for (long ms = 3350; ms <= 3550; ms += 50) {
            trim.update(at(ms), true, false, TARGET, TARGET - 70, TARGET - 70);
        }
        expectSettled(trim, false, "needing a new trim clears qualification");
        for (long ms = 3600; ms <= 4050; ms += 50) {
            trim.update(at(ms), true, false, TARGET, TARGET, TARGET);
        }
        expectSettled(trim, true, "a new trim must qualify again before the next batch");
        trim.update(at(4201), true, true, TARGET, TARGET, TARGET);
        expectSettled(trim, false, "sample gaps cannot retain an old trim qualification");
    }

    private static long at(long millis) {
        return millis * 1_000_000L;
    }

    private static void expect(double actual, double expected, String reason) {
        if (Math.abs(actual - expected) > 1e-9 || !Double.isFinite(actual)) {
            throw new AssertionError(reason + ": expected " + expected + ", got " + actual);
        }
        checks++;
    }

    private static void expectSettled(TurretCalibrationRpmTrim trim, boolean expected, String reason) {
        if (trim.isSettled() != expected) throw new AssertionError(reason);
        checks++;
    }
}
