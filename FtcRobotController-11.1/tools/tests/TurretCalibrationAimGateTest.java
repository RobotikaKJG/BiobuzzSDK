package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationAimGateTest {
    private static final long BASE_NS = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        TurretCalibrationAimGate gate = new TurretCalibrationAimGate();
        qualify(gate, 0);
        check(frame(gate, 420, 420, 1.5), "qualified aim holds at 1.5 degrees");
        check(gate.update(at(450), true, false, true, Double.NaN, 0, BASE_NS),
                "one failed preview does not discard a recent aim lock");
        check(gate.update(at(570), true, true, false, 1.4, at(570), BASE_NS),
                "duplicate frames retain the lock at the original freshness boundary");
        check(!gate.update(at(571), true, true, false, 1.4, at(571), BASE_NS),
                "duplicates do not extend freshness");
        check(!frame(gate, 590, 590, 1.4), "a new lock cannot start in the retention band");

        qualify(gate, 600);
        check(!frame(gate, 1020, 1020, -1.51), "a valid observation outside the retention band drops aim");
        check(!frame(gate, 1040, 1040, 0), "a single in-band sample cannot reacquire");

        qualify(gate, 1100);
        check(!gate.update(at(1520), true, false, true, Double.NaN, 0, at(1501)),
                "an advanced settle deadline invalidates the previous lock");
        qualify(gate, 1600);
        check(!gate.update(at(2020), false, true, true, 0, at(2020), BASE_NS),
                "motion or operator disable drops the lock immediately");
        check(!frame(gate, 2040, 2040, 0), "reenabling requires a fresh stability window");

        gate.reset();
        for (int offset = 0; offset <= 400; offset += 80) {
            check(!frame(gate, 2100 + offset, 2100 + offset, offset % 160 == 0 ? -0.8 : 0.8),
                    "large spread inside the entry band does not qualify");
        }
        gate.reset();
        check(!frame(gate, 2600, 2600, 0), "first distinct candidate does not qualify");
        for (int now = 2640; now <= 2720; now += 40) {
            check(!frame(gate, now, 2600, 0),
                    "repeated capture timestamps do not qualify even when labeled new");
        }
        qualify(gate, 2800);
        check(!gate.update(at(3220), true, false, false, Double.NaN, 0, BASE_NS + 4_000_000_000L),
                "invalid preview cannot maintain aim beyond a new settle deadline");
        qualify(gate, 3300);
        gate.reset();
        check(!gate.update(at(3720), true, true, false, 0, at(3720), BASE_NS),
                "a turret command reset requires new captures");
        quickConfirmationChecks();
        rowHoldChecks();
        System.out.println("Turret Aim Gate: " + checks + " checks passed");
    }

    private static void rowHoldChecks() {
        TurretCalibrationAimGate gate = new TurretCalibrationAimGate();
        for (int time = 0; time <= 480; time += 80) {
            check(!rowFrame(gate, time, time, false, Double.NaN, -.2),
                    "row-only frames cannot acquire opening aim");
        }
        qualifyPaired(gate, 500, 900);
        check(!gate.isHoldingFromRow(), "qualified opening is reported as the source");
        for (int time = 980; time <= 1220; time += 80) {
            check(rowFrame(gate, time + 20, time, false, Double.NaN, -.18),
                    "fresh consistent tag row bridges ambiguous opening pose");
            check(gate.isHoldingFromRow(), "row-supported lock is reported as such");
        }
        check(gate.update(at(1250), true, false, false, Double.NaN, at(1220), BASE_NS, true, -.18),
                "duplicate call preserves the row lock at the paired age limit");
        check(!gate.update(at(1251), true, false, false, Double.NaN, at(1220), BASE_NS, true, -.18),
                "duplicate call cannot retain expired paired opening");
        check(!gate.isHoldingFromRow(), "opening expiry clears row state");
        check(!rowFrame(gate, 1260, 1260, true, .4, -.2),
                "expired row fallback cannot instantly reacquire");

        qualifyPaired(gate, 1340, 1660);
        check(!rowFrame(gate, 1700, 1700, false, Double.NaN, 1.02),
                "a fresh row showing excessive opening error drops aim");
        qualifyPaired(gate, 1760, 2160);
        check(rowFrame(gate, 2240, 2240, false, Double.NaN, -.17), "fresh matching row can hold");
        check(rowFrame(gate, 2280, 2280, true, .8, -.2), "reacquired opening replaces row reference");
        check(!gate.isHoldingFromRow(), "reacquired opening becomes the source");
        check(rowFrame(gate, 2360, 2360, false, Double.NaN, .49), "bounded row drift retains aim");
        check(!gate.update(at(2511), true, false, false, Double.NaN, at(2460), BASE_NS, true, .49),
                "duplicates cannot refresh the original row capture age");

        gate.reset();
        for (int time = 2600; time < 2720; time += 60) {
            check(!rowFrame(gate, time, time, true, .4, -.2), "opening entry waits for 120 ms");
            check(!rowFrame(gate, time + 30, time + 30, false, Double.NaN, -.2),
                    "invalid frames never count as opening samples");
        }
        check(rowFrame(gate, 2720, 2720, true, .4, -.2),
                "brief missing poses do not restart qualifying consistent openings");
        qualify(gate, 3100);
        check(rowFrame(gate, 3580, 3580, false, Double.NaN, -.2),
                "ordinary opening recency can hold without a paired row");
        check(!gate.isHoldingFromRow(), "an unpaired row cannot refresh aim");
        check(!rowFrame(gate, 3660, 3660, false, Double.NaN, -.2),
                "unpaired row cannot keep an expired opening alive");
    }

    private static void quickConfirmationChecks() {
        TurretCalibrationAimGate gate = new TurretCalibrationAimGate();
        check(!frame(gate, 0, 0, .4), "one opening does not qualify");
        check(!frame(gate, 40, 40, 1.15), "one slightly high bearing does not qualify");
        check(Double.isNaN(gate.confirmedBearing(at(40))), "correction also needs fresh coverage");
        check(!frame(gate, 80, 80, .6), "three frames still need 120 ms of coverage");
        check(frame(gate, 120, 120, .35), "a stable centered mean qualifies despite a single noisy frame");
        check(Math.abs(gate.confirmedBearing(at(120))) <= 1, "centered average holds the turret");
        check(!frame(gate, 160, 160, 1.8), "a large error still drops a ready lock");
        check(!frame(gate, 220, 220, 1.85), "persistent off-center aim stays blocked");
        check(!frame(gate, 280, 280, 1.75), "an off-center mean never qualifies feeding");
        check(!frame(gate, 400, 400, 1.8), "expired noisy samples cannot qualify an off-center shot");
        check(gate.confirmedBearing(at(400)) > 1.5, "persistent signed error is available as a correction");
        check(Double.isNaN(gate.confirmedBearing(at(551))), "stale bearing cannot command a correction");
    }

    private static void qualifyPaired(TurretCalibrationAimGate gate, int startMs, int endMs) {
        gate.reset();
        for (int time = startMs; time <= endMs; time += 40) {
            check(rowFrame(gate, time, time, true, .4, -.2) == (time - startMs >= 120),
                    "only fresh stable opening captures can qualify aim");
        }
    }

    private static boolean rowFrame(TurretCalibrationAimGate gate, int nowMs, int captureMs,
                                    boolean openingValid, double bearingDeg, double rowBearingDeg) {
        return gate.update(at(nowMs), true, openingValid, true, bearingDeg, at(captureMs), BASE_NS,
                true, rowBearingDeg);
    }

    private static void qualify(TurretCalibrationAimGate gate, int startMs) {
        gate.reset();
        for (int delta = 0; delta <= 400; delta += 40) {
            check(frame(gate, startMs + delta, startMs + delta, 0.5) == (delta >= 120),
                    "aim lock needs 120 ms of distinct centered captures");
        }
    }

    private static boolean frame(TurretCalibrationAimGate gate, int nowMs, int captureMs, double bearingDeg) {
        return gate.update(at(nowMs), true, true, true, bearingDeg, at(captureMs), BASE_NS);
    }

    private static long at(int millis) {
        return BASE_NS + millis * 1_000_000L;
    }

    private static void check(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
        checks++;
    }
}
