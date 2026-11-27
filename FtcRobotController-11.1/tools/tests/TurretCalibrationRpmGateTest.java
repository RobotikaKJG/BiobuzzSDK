package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationRpmGateTest {
    private static final double RPM = 3170;
    private static int checks;

    public static void main(String[] args) {
        qualificationAndRecovery();
        openLatchRequalifiesSooner();
        checkBatchBand();
        resetsAndSampleGaps();
        System.out.println("Turret calibration RPM gate: " + checks + " checks passed");
    }

    private static void qualificationAndRecovery() {
        TurretCalibrationRpmGate gate = new TurretCalibrationRpmGate();
        expect(gate, 0, true, RPM, RPM, RPM - 80, false, "hold band cannot qualify a slower motor");
        expect(gate, 10, true, RPM, RPM, RPM, false, "one good sample cannot qualify");
        expect(gate, 120, true, RPM, RPM, RPM + 70, false, "overspeed breaks the qualification window");
        expect(gate, 130, true, RPM, RPM, RPM, false, "qualification restarts after overspeed");
        expect(gate, 279, true, RPM, RPM + 60, RPM - 60, false, "149 ms is not enough");
        expect(gate, 280, true, RPM, RPM + 60, RPM - 60, true, "both motors qualify after 150 ms");
        expect(gate, 281, true, RPM, RPM + 90, RPM - 90, true, "hold band accepts a small speed variation");
        expect(gate, 282, true, RPM, RPM, RPM - 96, false, "slower motor outside hold band stops feeding");
        expect(gate, 283, true, RPM, RPM, RPM - 80, false, "recovery still needs the tighter band");
        expect(gate, 300, true, RPM, RPM, RPM, false, "recovery starts a new qualification window");
        expect(gate, 450, true, RPM, RPM, RPM, true, "recovery qualifies after 150 ms");
        expect(gate, 451, true, RPM, RPM + 96, RPM, false, "faster motor outside hold band stops feeding");
    }

    private static void resetsAndSampleGaps() {
        TurretCalibrationRpmGate gate = new TurretCalibrationRpmGate();
        expect(gate, 0, true, RPM, RPM, RPM, false, "first sample starts qualification");
        expect(gate, 151, true, RPM, RPM, RPM, false, "gap greater than 150 ms resets qualification");
        expect(gate, 301, true, RPM, RPM, RPM, true, "150 ms sample gap is permitted");
        expect(gate, 452, true, RPM, RPM, RPM, false, "gap greater than 150 ms resets an already qualified gate");
        expect(gate, 602, true, RPM, RPM, RPM, true, "continuous samples qualify again");
        expect(gate, 603, true, 3180, 3180, 3180, false, "changed target resets even within both bands");
        expect(gate, 753, true, 3180, 3180, 3180, true, "new target qualifies independently");
        expect(gate, 754, false, 3180, 3180, 3180, false, "disabling immediately clears readiness");
        expect(gate, 904, true, 3180, 3180, 3180, false, "enabling does not inherit the old window");
        expect(gate, 1054, true, 3180, 3180, 3180, true, "re-enabled gate can qualify again");
        expect(gate, 1055, true, 3180, Double.NaN, 3180, false, "invalid reading immediately blocks feeding");
        expect(gate, 1056, true, 0, 0, 0, false, "zero target cannot qualify");
        expect(gate, 1206, true, 0, 0, 0, false, "idle motors cannot qualify");
    }

    private static void openLatchRequalifiesSooner() {
        TurretCalibrationRpmGate gate = new TurretCalibrationRpmGate();
        expect(gate, 0, true, RPM, RPM, RPM, false, "initial qualification starts with the latch closed");
        expect(gate, 150, true, RPM, RPM, RPM, true, "initial qualification takes 150 ms");
        expect(gate, 170, true, true, RPM, RPM, 3043, false, "an open latch still requires speed");
        expect(gate, 200, true, true, RPM, RPM, RPM, false, "both motors back in band start recovery");
        expect(gate, 225, true, true, RPM, 3086, RPM, false, "a renewed dip restarts recovery");
        expect(gate, 240, true, true, RPM, RPM, RPM, false, "one good recovery reading is insufficient");
        expect(gate, 290, true, true, RPM, RPM, 3129, false, "50 ms is too short");
        expect(gate, 300, true, true, RPM, 3129, RPM, true, "feed can resume after 60 ms at speed");
        expect(gate, 330, true, true, RPM, RPM, 3000, false, "another dip still stops feed");
        expect(gate, 350, true, true, RPM, RPM, RPM, false, "start another recovery");
        expect(gate, 410, true, RPM, RPM, RPM, false, "a closed latch restores the full check");
        expect(gate, 500, true, RPM, RPM, RPM, true, "latch can reopen after 150 ms");
    }

    private static void checkBatchBand() {
        expectBatchBand(2957, 3000, true, "batch tolerates the load dip recorded on the robot");
        expectBatchBand(2957.1, 2914.3, true, "the measured encoder step does not interrupt a batch");
        expectBatchBand(2900, RPM, false, "one significantly slow motor ends the batch");
        expectBatchBand(RPM, 3450, false, "significant overspeed ends the batch");
        expectBatchBand(Double.NaN, RPM, false, "missing motor speed ends the batch");
    }

    private static void expectBatchBand(double motor1, double motor2, boolean expected, String reason) {
        boolean actual = TurretCalibrationRpmGate.isUsableDuringBatch(RPM, motor1, motor2);
        if (actual != expected) throw new AssertionError(reason + ": expected " + expected + ", got " + actual);
        checks++;
    }

    private static void expect(TurretCalibrationRpmGate gate, long millis, boolean enabled,
                               double target, double motor1, double motor2, boolean expected, String reason) {
        expect(gate, millis, enabled, false, target, motor1, motor2, expected, reason);
    }

    private static void expect(TurretCalibrationRpmGate gate, long millis, boolean enabled, boolean latchOpen,
                               double target, double motor1, double motor2, boolean expected, String reason) {
        boolean actual = gate.update(millis * 1_000_000L, enabled, latchOpen, target, motor1, motor2);
        if (actual != expected) throw new AssertionError(reason + ": expected " + expected + ", got " + actual);
        checks++;
    }
}
