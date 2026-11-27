package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

public final class TurretCalibrationControlsTest {
    private static final long BASE = 1_000_000_000L;
    private static int checks;

    public static void main(String[] args) {
        aimChecks();
        manualFeedChecks();
        manualLatchChecks();
        manualOpenLoadingChecks();
        combinedLoadingChecks();
        autoShotChecks();
        autoRpmRecoveryChecks();
        sensorlessFeedChecks();
        sensorlessStagingWithLatchFeedbackChecks();
        timedBatchChecks();
        sensorlessMovingRecoveryChecks();
        System.out.println("Turret calibration controls: " + checks + " checks passed");
    }

    private static void aimChecks() {
        aim(60, 0, 301, 45, "large positive bearing uses the proportional correction");
        aim(-60, 0, 301, -45, "large negative bearing uses the proportional correction");
        aim(8, 4, 301, 6, "coarse correction damps the remaining bearing error");
        aim(2, 4, 551, 1.5, "small residual uses proportional correction after settling");
        aim(1, 4, 551, 0, "one-degree deadband holds position");
        aim(-0.9, -4, 551, 0, "deadband is symmetric");
        aim(60, 0, 0, Double.NaN, "frame at command time cannot update aim");
        aim(60, 0, -10, Double.NaN, "before-command frame cannot update aim");
        aim(60, 0, 299, Double.NaN, "coarse correction waits before moving again");
        aim(3, 12, 549, Double.NaN, "small residual waits for the previous correction to settle");
        aim(-60, 12, 549, Double.NaN, "apparent overshoot does not immediately reverse the turret");
        aim(-60, 12, 551, -45, "a persistent reverse error is corrected after settling");
        aim(Double.NaN, 0, 550, Double.NaN, "invalid vision bearing cannot update aim");
        aim(Double.POSITIVE_INFINITY, 0, 550, Double.NaN, "infinite vision bearing cannot update aim");
    }

    private static void manualFeedChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, false, false, false, "held shoot on startup must be released before use");
        feed.update(at(500), true, true, false, false, true, false, true, true, false, .2);
        expect(feed, false, false, false, "holding shoot indefinitely cannot start a shot from startup");
        feed.update(at(501), false, false, false, false, true, false, true, true, false, .2);
        expect(feed, false, false, false, "ready flywheel alone cannot start a shot");
        feed.update(at(502), true, false, false, false, true, false, false, true, false, .2);
        expect(feed, true, false, false, "manual request waits for RPM with latch closed");
        feed.update(at(601), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, true, true, false, "RPM readiness opens latch before powering transfer");
        feed.update(at(800), true, false, false, false, true, false, true, false, false, .2);
        expect(feed, true, true, false, "transfer waits for the latch to settle");
        feed.update(at(801), true, false, false, false, true, false, true, false, false, .2);
        expect(feed, true, true, true, "settled open latch allows manual transfer");
        feed.update(at(802), true, false, false, false, true, false, false, false, false, .2);
        expect(feed, true, false, false, "RPM drop stops transfer and closes latch immediately");
        feed.update(at(950), true, false, false, false, true, false, true, false, false, .2);
        expect(feed, true, true, false, "RPM recovery requires another latch settle interval");
        feed.update(at(1149), true, false, false, false, true, false, true, false, false, .2);
        expect(feed, true, true, false, "old latch timer cannot shorten the new interval");
        feed.update(at(1150), true, false, false, false, true, false, true, false, false, .2);
        expect(feed, true, true, true, "held shot resumes after recovery and latch settling");
        feed.update(at(1151), false, false, false, false, true, false, true, false, false, .2);
        expect(feed, false, false, false, "releasing shoot stops transfer and locks latch");

        feed.update(at(1200), false, true, false, false, true, false, true, false, false, .2);
        expect(feed, false, false, true, "transfer toggle loads without opening latch or starting shot");
        feed.update(at(1201), false, true, false, false, true, false, true, false, false, .2);
        expect(feed, false, false, false, "second transfer toggle cancels loading");
        feed.update(at(1202), false, true, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, true, "transfer can stage a ball with flywheel stopped");
        feed.update(at(1300), false, false, false, false, true, false, false, true, true, .2);
        expect(feed, false, false, false, "both staging sensors stop loading at the closed latch");
        feed.update(at(1301), false, false, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, false, "clear staging sensor cannot restart loading on its own");
        feed.update(at(1302), false, true, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, false, "Square turns off the loading request even when already stopped for a full queue");
        feed.update(at(1303), false, true, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, true, "a fresh loading request clears the full queue pause");
        feed.update(at(1304), true, true, false, false, true, false, false, false, false, .2);
        expect(feed, true, false, false, "shoot cancels loading and ignores transfer toggle while waiting");
        feed.update(at(1305), false, false, false, false, true, false, true, false, false, .2);
        expect(feed, false, false, false, "cancelled loading stays off after shoot release");

        feed.update(at(1400), true, false, false, false, true, false, true, true, false, Double.NaN);
        expect(feed, true, false, false, "invalid latch time keeps latch closed and transfer stopped");
        feed.update(at(4899), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, true, true, false, "latch cannot use elapsed time from invalid configuration");
        feed.update(at(4900), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, false, false, false, "3.5-second shot cap includes spin-up and latch wait");
        feed.update(at(5100), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, false, false, false, "timeout cannot rearm while shoot stays held");
        feed.update(at(5101), false, false, false, false, true, false, true, true, false, .2);
        feed.update(at(5102), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, true, true, false, "a release and new press can start another shot");
    }

    private static void manualLatchChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), false, true, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, true, "loading can start with a locked latch");
        feed.update(at(1), false, false, true, false, true, false, false, false, false, .2);
        expectAuto(feed, false, true, true, false, "manual unlock preserves intake and stops transfer while the latch moves");
        feed.update(at(2), false, false, false, false, true, false, true, false, false, .2);
        expectAuto(feed, false, true, true, false, "transfer waits for manual latch settling even at speed");
        feed.update(at(3), false, true, true, false, true, false, true, false, false, .2);
        expectAuto(feed, false, false, false, false, "simultaneous lock and load commands give the latch priority");
        feed.update(at(4), false, true, false, false, true, false, false, false, false, .2);
        expect(feed, false, false, true, "a new load command works after relocking");

        feed.update(at(5), false, true, true, false, true, false, false, true, false, .2);
        expectAuto(feed, false, true, true, false, "simultaneous unlock and load commands preserve the existing intake request");
        feed.update(at(305), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, true, true, false, "manual shot starts a fresh settle interval even with the latch open");
        feed.update(at(504), true, false, true, false, true, false, true, true, false, .2);
        expect(feed, true, true, false, "manual latch toggle cannot interrupt shot settling");
        feed.update(at(505), true, false, false, false, true, false, true, true, false, .2);
        expect(feed, true, true, true, "transfer starts after settling under shot control");
        feed.update(at(506), false, false, false, false, true, false, true, false, false, .2);
        expect(feed, false, false, false, "releasing shoot relocks instead of restoring manual unlock");
    }

    private static void combinedLoadingChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), false, true, false, false, true, false, false, false, false, .2);
        check(feed.isIntakeRunning() && feed.isTransferRunning() && !feed.isLatchOpen(),
                "load toggle runs both motors with the latch closed");
        feed.update(at(1), false, false, false, false, true, false, false, true, false, .2);
        check(feed.isIntakeRunning() && !feed.isTransferRunning(),
                "staged ball stops transfer and leaves intake running");
        feed.update(at(2), false, false, false, false, true, false, false, false, false, .2);
        check(feed.isIntakeRunning() && !feed.isTransferRunning(),
                "brief clear reading cannot restart transfer after staging");
        feed.update(at(3), false, false, false, false, true, false, false, true, true, .2);
        check(!feed.isIntakeRunning() && !feed.isTransferRunning(),
                "full intake and staged transfer stop loading");
        feed.update(at(4), false, false, false, false, true, false, false, false, false, .2);
        check(!feed.isIntakeRunning() && !feed.isTransferRunning(),
                "sensor dropout cannot clear a full staging pause");
        feed.update(at(5), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, false, false, false, "spinning up with the latch locked does not release a full queue");
        feed.update(at(6), false, false, true, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, true, false, "opening the latch resumes intake after staging filled");
        feed.update(at(205), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, true, false, "a full staged queue does not bypass latch settling");
        feed.update(at(206), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, true, true, "opening the latch after Square and spin-up feeds the queue without another press");
        feed.update(at(207), false, false, true, false, true, false, true, true, true, .2);
        expectAuto(feed, false, false, false, false, "closing the latch clears the previous loading request");
        feed.update(at(208), false, true, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, false, false, false, "another Square request can stage an already full queue");
        feed.update(at(209), false, true, false, false, true, false, true, true, true, .2);
        feed.update(at(210), false, true, true, false, true, false, true, true, true, .2);
        feed.update(at(410), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, false, false, "Square can turn off a full queue; unlocking at speed cannot restart it");
    }

    private static void manualOpenLoadingChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), false, false, true, false, true, false, false, true, true, .2);
        expectAuto(feed, false, true, false, false, "Triangle alone opens the latch without starting either motor");
        feed.update(at(1), false, true, false, false, true, false, false, true, true, .2);
        expectAuto(feed, false, true, true, false, "Square starts intake with an open latch even when both sensors see balls");
        feed.update(at(199), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, true, false, "transfer waits for the manually opened latch to settle");
        feed.update(at(200), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, true, true, "settled latch and RPM allow both motors");
        feed.update(at(201), false, false, false, false, true, false, false, true, true, .2);
        expectAuto(feed, false, true, true, false, "low RPM stops open-latch transfer but intake keeps running");
        feed.update(at(202), false, true, false, false, true, false, true, true, true, .2);
        expectAuto(feed, false, true, false, false, "Square stops both motors with the latch still open");
    }

    private static void autoShotChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, false, false, false, false, "sensor readiness alone never requests auto shooting");
        feed.update(at(1), false, false, false, true, false, true, true, true, true, .2);
        expectAuto(feed, true, false, false, false, "Cross can arm while moving but both motors wait");
        feed.update(at(2), false, false, false, false, true, false, false, false, false, .2);
        expectAuto(feed, true, false, true, true, "auto stages with the latch locked before aim or RPM is ready");
        feed.update(at(3), false, false, false, false, true, true, false, true, false, .2);
        expectAuto(feed, true, false, true, false, "staged transfer stops while intake and RPM continue");
        feed.update(at(4), false, false, false, false, true, true, true, false, true, .2);
        expectAuto(feed, true, false, true, true, "intake-only ball requests staging instead of opening the latch");
        feed.update(at(5), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, true, false, false, false, "full loading stops both motors but waits for aim");
        feed.update(at(6), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, false, false, "all readiness opens latch and holds both motors");
        feed.update(at(205), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, false, false, "auto feed waits the full latch settle time");
        feed.update(at(206), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, true, true, "auto feeds when latch settles");
        feed.update(at(207), false, false, false, false, true, false, true, true, true, .2);
        expectAuto(feed, true, false, false, false, "lost aim stops feeding without disarming");
        feed.update(at(208), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, false, false, "reacquired aim reopens the latch and waits");
        feed.update(at(408), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, true, true, "recovered aim resumes auto feed");
        feed.update(at(409), false, false, false, false, true, true, false, true, false, .2);
        expectAuto(feed, true, true, false, false, "a brief RPM loss stops both motors without relocking");
        feed.update(at(410), false, false, false, false, true, true, true, true, false, .2);
        expectAuto(feed, true, true, true, true, "quick RPM recovery resumes without reopening the settled latch");
        feed.update(at(411), false, false, false, false, false, true, true, true, false, .2);
        expectAuto(feed, true, false, false, false, "motion closes latch and pauses without disarming");

        feed.update(at(5213), false, false, false, false, true, false, false, false, false, .2);
        expectAuto(feed, true, false, true, true, "old auto timeout cannot disarm staging");
        feed.update(at(5220), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(5420), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(5421), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(5800), false, false, false, false, true, true, true, false, true, .2);
        feed.update(at(5900), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(6399), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "an intake sensor hit restarts the 500 ms clear timer");
        feed.update(at(6400), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, true, true, "clear queue returns to closed-latch loading and stays armed");
        feed.update(at(6401), false, false, false, false, true, true, true, true, false, .2);
        expectAuto(feed, true, true, false, false, "newly staged ball starts another auto cycle");
        feed.update(at(6402), false, false, false, true, true, true, true, true, false, .2);
        expectAuto(feed, false, false, false, false, "second Cross stops auto and locks the latch");

        feed.update(at(6403), false, false, false, true, true, false, false, false, false, .2);
        feed.update(at(6404), false, true, false, false, true, false, false, false, false, .2);
        expectAuto(feed, false, false, false, false, "Square stops running motors when overriding auto");
        feed.update(at(6405), false, true, false, false, true, false, false, false, false, .2);
        expectAuto(feed, false, false, true, true, "a new Square press starts manual loading");
        feed.update(at(6406), false, false, false, true, true, false, false, false, false, .2);
        feed.update(at(6407), false, false, true, false, true, false, false, false, false, .2);
        expectAuto(feed, false, true, false, false, "Triangle overrides auto and opens a previously locked latch");
        feed.update(at(6408), false, false, false, true, true, true, true, true, false, .2);
        feed.update(at(6409), false, false, true, false, true, true, true, true, false, .2);
        expectAuto(feed, false, false, false, false, "Triangle overrides auto and locks a previously open latch");
    }

    private static void autoRpmRecoveryChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed();
        feed.update(at(0), false, false, false, true, true, true, true, true, true, .2);
        feed.update(at(200), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(201), false, false, false, false, true, true, false, true, true, .2);
        feed.update(at(950), false, false, false, false, true, true, false, true, true, .2);
        expectAuto(feed, true, true, false, false, "the open latch is held only during the RPM recovery window");
        feed.update(at(951), false, false, false, false, true, true, false, true, true, .2);
        expectAuto(feed, true, false, false, false, "a sustained RPM dip locks the latch against a staged queue");
        feed.update(at(952), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, false, false, "following closure RPM recovery reopens the latch without feeding");
        feed.update(at(1151), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, false, false, "the actual reopening restarts the latch settle delay");
        feed.update(at(1152), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, true, true, true, "feeding resumes when the reopened latch settles");

        feed.update(at(1153), false, false, false, false, true, true, false, true, true, .2);
        feed.update(at(1154), false, false, false, false, true, false, false, true, true, .2);
        expectAuto(feed, true, false, false, false, "loss of aim overrides open-latch RPM recovery");
        feed.update(at(1155), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(1355), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(1356), false, false, false, false, true, true, false, true, true, .2);
        feed.update(at(1357), false, false, false, false, false, true, false, true, true, .2);
        expectAuto(feed, true, false, false, false, "driving overrides open-latch RPM recovery");

        feed.update(at(1358), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(1558), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(1990), false, false, false, false, true, true, false, false, false, .2);
        feed.update(at(2540), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "time spent paused does not finish draining the queue");
        feed.update(at(3039), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "resumed feeding gets a fresh queue-clear interval");
        feed.update(at(3040), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, true, true, "the next load starts after a full clear interval");

        feed.update(at(3041), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(3241), false, false, false, false, true, true, true, true, true, .2);
        feed.update(at(3242), false, false, false, false, true, true, false, true, true, .2);
        feed.update(at(3992), false, false, false, false, true, true, true, true, true, .2);
        expectAuto(feed, true, false, false, false, "a late recovered sample cannot bypass the latch-hold deadline");
    }

    private static void sensorlessFeedChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(false);
        feed.update(at(0), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, false, false, false, false, "readiness never starts sensorless feeding by itself");
        feed.update(at(1), false, true, false, false, true, false, false, true, true, .2);
        expectAuto(feed, false, false, true, true, "sensorless Square runs both loading motors");
        feed.update(at(2), false, true, false, false, true, false, false, false, false, .2);
        expectAuto(feed, false, false, false, false, "sensorless Square can stop loading");
        feed.update(at(100), false, false, false, true, false, true, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "sensorless auto arms while moving but does not load");
        feed.update(at(200), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, true, true, "sensorless auto starts closed-latch loading when still");
        feed.update(at(600), false, false, false, false, false, true, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "motion stops loading and interrupts staging");
        feed.update(at(700), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(1149), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, true, true, "staging restarts and waits for latch close plus loading time");
        feed.update(at(1150), false, false, false, false, true, false, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "timed loading stops while waiting for aim");
        feed.update(at(1151), false, false, false, false, true, true, false, false, false, .2);
        expectAuto(feed, true, false, false, false, "timed loading stops while waiting for flywheel speed");
        feed.update(at(1152), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "timed staging and readiness can open the latch without sensors");
        feed.update(at(1351), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "sensorless auto still waits for the open latch to settle");
        feed.update(at(1352), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "sensorless auto feeds after the latch settles");
        feed.update(at(2000), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "missing sensors cannot claim the queue is empty");
        feed.update(at(2001), false, false, false, false, true, true, false, false, false, .2, true, true, true);
        expectAuto(feed, true, true, true, true, "normal speed dip leaves sensorless feed running");
        feed.update(at(2100), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "brief speed recovery resumes feed without sensors");
        feed.update(at(2101), false, false, false, false, true, false, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "loss of aim stops feed while holding the latch open");
        feed.update(at(2102), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "reacquired aim resumes without a new latch settle");
        feed.update(at(2302), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "sensorless feeding stays active after aim recovers");
        feed.update(at(2303), false, false, false, false, true, true, false, false, false, .2);
        expectAuto(feed, true, true, false, false, "a flywheel dip stops the motors with the latch held open");
        feed.update(at(4802), false, false, false, false, true, true, false, false, false, .2);
        expectAuto(feed, true, true, false, false, "the latch is still open just before 2.5 seconds");
        feed.update(at(4803), false, false, false, false, true, true, false, false, false, .2);
        expectAuto(feed, true, false, false, false, "prolonged RPM loss locks without repeating loading");
        feed.update(at(4804), false, false, false, false, true, true, false, false, false, .2);
        expectAuto(feed, true, false, false, false, "waiting for RPM does not send another loading pulse");
        feed.update(at(4805), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "qualified RPM reopens the completed stage without restaging");
        feed.update(at(4806), false, false, false, false, false, true, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "a control override locks the latch and resets staging");
        feed.update(at(4807), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, true, true, "returning from motion starts a fresh timed stage");
        feed.update(at(5257), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "a fresh stage opens the latch after its full interval");
        feed.update(at(5258), false, false, false, true, true, true, true, false, false, .2);
        expectAuto(feed, false, false, false, false, "Cross turns sensorless auto off and locks the latch");
    }

    private static void timedBatchChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(false);
        feed.update(at(0), false, false, false, true, true, true, true, false, false, .2);
        feed.update(at(450), false, false, false, false, true, false, false, false, false, .2, true, true, true);
        expectAuto(feed, true, false, false, false, "batch hold checks cannot start a batch");
        feed.update(at(500), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, false, false, "normal qualification opens the latch");
        feed.update(at(699), false, false, false, false, true, true, true, false, false, .2);
        check(!feed.isTimedBatchRunning(), "latch settling does not consume the batch window");
        feed.update(at(700), false, false, false, false, true, true, true, false, false, .2);
        check(feed.isTimedBatchRunning(), "feed starts the 1.5-second batch window");
        feed.update(at(820), false, false, false, false, true, false, false, false, false, .2, true, true, true);
        expectAuto(feed, true, true, true, true, "live shot and speed allow continuous feed without requalifying");
        feed.update(at(2199), false, false, false, false, true, false, false, false, false, .2, true, true, true);
        expectAuto(feed, true, true, true, true, "batch holds until its original deadline");
        feed.update(at(2200), false, false, false, false, true, true, false, false, false, .2, true, true, true);
        expectAuto(feed, true, true, false, false, "at a batch boundary, a speed dip stops transfer but leaves the latch open");
        check(!feed.isTimedBatchRunning() && feed.isAutoRpmRecovering(), "expired batch mode becomes RPM recovery");
        feed.update(at(2450), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "speed recovery feeds immediately with the latch already open");
        feed.update(at(3950), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "a ready batch boundary never cycles the latch or stops transfer");
        feed.update(at(5450), false, false, false, false, true, false, true, false, false, .2, true, true, true);
        expectAuto(feed, true, true, false, false, "usable live aim keeps the latch open during reconfirmation");
        feed.update(at(5490), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "confirmed aim resumes feed without cycling the latch");
        feed.update(at(5491), false, false, false, true, true, false, false, false, false, .2, true, true, true);
        expectAuto(feed, false, false, false, false, "Cross cancels an active batch immediately");
    }

    private static void sensorlessStagingWithLatchFeedbackChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(false);
        updatePhysicalStaging(feed, 300, true, true, 0);
        expectAuto(feed, true, false, true, true, "an already-settled latch stages immediately");
        updatePhysicalStaging(feed, 549, false, true, 0);
        expectAuto(feed, true, false, true, true, "settled latch requires 250 ms of transfer staging");
        updatePhysicalStaging(feed, 550, false, true, 0);
        expectAuto(feed, true, true, false, false, "known-closed latch avoids a redundant close delay");
        updatePhysicalStaging(feed, 749, false, true, 0);
        expectAuto(feed, true, true, false, false, "latch opening still needs its full settle interval");
        updatePhysicalStaging(feed, 750, false, true, 0);
        expectAuto(feed, true, true, true, true, "feeding starts after the latch settles open");

        TurretCalibrationManualFeed manualLatch = new TurretCalibrationManualFeed(false);
        manualLatch.update(at(0), false, false, true, false, true, false, true, false, false, .2);
        expectAuto(manualLatch, false, true, false, false, "manual latch starts open");
        updatePhysicalStaging(manualLatch, 500, true, true, -300);
        expectAuto(manualLatch, true, false, true, false, "auto closes an open latch before staging transfer");
        updatePhysicalStaging(manualLatch, 714, false, true, 515);
        expectAuto(manualLatch, true, false, true, false, "a new close waits for hardware settlement");
        updatePhysicalStaging(manualLatch, 725, false, true, 515);
        expectAuto(manualLatch, true, false, true, true, "elapsed staging starts with the actual transfer request");
        updatePhysicalStaging(manualLatch, 974, false, true, 515);
        expectAuto(manualLatch, true, false, true, true, "the uncommanded interval does not count as staging");
        updatePhysicalStaging(manualLatch, 975, false, true, 515);
        expectAuto(manualLatch, true, true, false, false, "full transfer staging allows the latch to open");
        updatePhysicalStaging(manualLatch, 976, false, false, 515);
        expectAuto(manualLatch, true, false, false, false, "lost aim closes the starting latch before feed");
        updatePhysicalStaging(manualLatch, 1176, false, true, 977);
        expectAuto(manualLatch, true, false, false, false, "completed staging cannot reopen an unsettled latch");
        updatePhysicalStaging(manualLatch, 1177, false, true, 977);
        expectAuto(manualLatch, true, true, false, false, "settled closure retains the previous completed stage");
    }

    private static void updatePhysicalStaging(TurretCalibrationManualFeed feed, long nowMs, boolean autoToggle,
                                              boolean aim, long latchLockedMs) {
        feed.update(at(nowMs), false, false, false, autoToggle, true, aim, true, false, false,
                .2, aim, true, true, at(latchLockedMs));
    }

    private static void sensorlessMovingRecoveryChecks() {
        TurretCalibrationManualFeed feed = new TurretCalibrationManualFeed(false);
        feed.update(at(0), false, false, false, true, true, true, true, false, false, .2);
        feed.update(at(450), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(451), false, false, false, false, true, false, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "loss of aim before feeding closes the starting latch");
        feed.update(at(500), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(700), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(730), false, false, false, false, true, false, true, false, false, .2, false, true, true);
        expectAuto(feed, true, true, false, false, "an invalid moving solution stops both motors with the gate open");
        feed.update(at(750), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "a fresh moving solution resumes without reopening");
        feed.update(at(810), false, false, false, false, false, true, true, false, false, .2, true, true, true);
        expectAuto(feed, true, true, false, false, "missing odometry blocks stale aim even when controls are allowed");
        feed.update(at(870), false, false, false, false, true, false, true, false, false, .2, true, true, true);
        expectAuto(feed, true, true, false, false, "the handoff must fully requalify aim before feeding");
        feed.update(at(900), false, false, false, false, true, true, false, false, false, .2, true, true, true);
        expectAuto(feed, true, true, false, false, "returning aim alone cannot feed before RPM is ready");
        feed.update(at(3309), false, false, false, false, true, true, false, false, false, .2, true, false, true);
        expectAuto(feed, true, true, false, false, "alternating recovery reasons retain the original deadline");
        feed.update(at(3310), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, false, false, false, "even a recovered sample at the deadline closes the latch");
        feed.update(at(3311), false, false, false, false, true, true, true, false, false, .2);
        feed.update(at(3511), false, false, false, false, true, true, true, false, false, .2);
        expectAuto(feed, true, true, true, true, "a later batch uses the normal latch opening sequence");
        feed.update(at(3512), false, false, false, false, false, false, true, false, false, .2, false, true, false);
        expectAuto(feed, true, false, false, false, "a manual turret override bypasses recovery and closes the latch");
    }

    private static void expectAuto(TurretCalibrationManualFeed feed, boolean active, boolean latch,
                                   boolean intake, boolean transfer, String reason) {
        check(feed.isAutoShotActive() == active && !feed.isShotActive() && feed.isLatchOpen() == latch
                        && feed.isIntakeRunning() == intake && feed.isTransferRunning() == transfer,
                reason + ": " + feed.getStatus());
    }

    private static void aim(double bearing, double previous, long elapsedMillis, double expected, String reason) {
        double actual = TurretCalibrationAim.correctionDegrees(bearing, previous, at(elapsedMillis), BASE);
        check(Double.isNaN(expected) ? Double.isNaN(actual) : Math.abs(actual - expected) < 1e-9,
                reason + ": expected " + expected + ", got " + actual);
    }

    private static void expect(TurretCalibrationManualFeed feed, boolean shot, boolean latch, boolean transfer,
                               String reason) {
        check(feed.isShotActive() == shot && feed.isLatchOpen() == latch && feed.isTransferRunning() == transfer,
                reason + ": " + feed.getStatus());
    }

    private static long at(long millis) {
        return BASE + millis * 1_000_000L;
    }

    private static void check(boolean condition, String reason) {
        if (!condition) throw new AssertionError(reason);
        checks++;
    }
}
