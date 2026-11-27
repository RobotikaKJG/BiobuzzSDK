package org.firstinspires.ftc.teamcode.Main.ManualOpModes;

final class TurretCalibrationManualFeed {
    private static final long MAX_SHOT_NS = 3_500_000_000L;
    private static final long AUTO_CLEAR_NS = 500_000_000L;
    private static final long AUTO_RPM_RECOVERY_NS = 750_000_000L;
    private static final long SENSORLESS_LATCH_RECOVERY_NS = 2_500_000_000L;
    private static final long SENSORLESS_STAGE_NS = 250_000_000L;
    private static final long SENSORLESS_BATCH_NS = 1_500_000_000L;
    private static final long NOT_STAGING = Long.MIN_VALUE;
    private static final long NOT_FEEDING = Long.MIN_VALUE;
    private static final long NO_LATCH_CLOSE_TIME = Long.MIN_VALUE;

    private final boolean ballSensorsPresent;
    private boolean shootReleased;
    private boolean shotActive;
    private boolean autoShotActive;
    private boolean loadingRequested;
    private boolean transferStaged;
    private boolean loadingFull;
    private boolean manualLatchOpen;
    private boolean latchOpen;
    private boolean transferRunning;
    private boolean intakeRunning;
    private long shotStartedNs;
    private long emptySinceNs;
    private boolean emptyWhileFeeding;
    private boolean autoRpmRecovering;
    private long autoRpmRecoveryStartedNs;
    private long latchOpenedNs;
    private long sensorlessStageStartedNs = NOT_STAGING;
    private long sensorlessBatchStartedNs = NOT_FEEDING;
    private long sensorlessRecoveryStartedNs = NOT_FEEDING;
    private boolean fedWithOpenLatch;
    private String status = "Idle";

    TurretCalibrationManualFeed() {
        this(true);
    }

    TurretCalibrationManualFeed(boolean ballSensorsPresent) {
        this.ballSensorsPresent = ballSensorsPresent;
    }

    void update(long nowNs, boolean shootHeld, boolean loadToggle, boolean latchToggle,
                boolean autoToggle, boolean canAutoShoot, boolean aimReady, boolean rpmReady,
                boolean transferBall, boolean intakeBall, double latchSettleSec) {
        update(nowNs, shootHeld, loadToggle, latchToggle, autoToggle, canAutoShoot, aimReady,
                rpmReady, transferBall, intakeBall, latchSettleSec, aimReady, rpmReady, canAutoShoot);
    }

    void update(long nowNs, boolean shootHeld, boolean loadToggle, boolean latchToggle,
                boolean autoToggle, boolean canAutoShoot, boolean aimReady, boolean rpmReady,
                boolean transferBall, boolean intakeBall, double latchSettleSec,
                boolean batchAimUsable, boolean batchRpmUsable, boolean autoControlsAllowed) {
        update(nowNs, shootHeld, loadToggle, latchToggle, autoToggle, canAutoShoot, aimReady,
                rpmReady, transferBall, intakeBall, latchSettleSec, batchAimUsable, batchRpmUsable,
                autoControlsAllowed, NO_LATCH_CLOSE_TIME);
    }

    void update(long nowNs, boolean shootHeld, boolean loadToggle, boolean latchToggle,
                boolean autoToggle, boolean canAutoShoot, boolean aimReady, boolean rpmReady,
                boolean transferBall, boolean intakeBall, double latchSettleSec,
                boolean batchAimUsable, boolean batchRpmUsable, boolean autoControlsAllowed,
                long latchLockedNs) {
        double latchSettleNs = latchSettleSec * 1e9;
        boolean closeTimeKnown = latchLockedNs != NO_LATCH_CLOSE_TIME;
        // Sample before any state changes so a just-commanded closure cannot reuse the old timestamp.
        boolean closedLatchSettled = !closeTimeKnown || (!latchOpen && nowNs >= latchLockedNs
                && nowNs - latchLockedNs >= latchSettleNs);
        double stageDurationNs = SENSORLESS_STAGE_NS + (closeTimeKnown ? 0 : latchSettleNs);
        transferBall &= ballSensorsPresent;
        intakeBall &= ballSensorsPresent;
        boolean loadingMotorsWereRunning = transferRunning || intakeRunning;
        transferRunning = false;
        intakeRunning = false;

        if (shootHeld) {
            if (autoShotActive) stopAutoShot("Auto shot cancelled by manual shot");
            updateManualShot(nowNs, rpmReady, latchSettleSec);
            return;
        }

        shootReleased = true;
        shotActive = false;
        if (autoShotActive) {
            if (autoToggle || latchToggle || loadToggle) {
                boolean wasOpen = latchOpen;
                stopAutoShot("Auto shooting off");
                if (autoToggle || (loadToggle && !latchToggle && loadingMotorsWereRunning)) return;
                manualLatchOpen = wasOpen && latchToggle;
            } else {
                updateAutoShot(nowNs, canAutoShoot, aimReady, rpmReady, transferBall,
                        intakeBall, latchSettleSec, batchAimUsable, batchRpmUsable, autoControlsAllowed,
                        closedLatchSettled, stageDurationNs);
                return;
            }
        }

        if (autoToggle) {
            stopLoading();
            manualLatchOpen = false;
            autoShotActive = true;
            resetAutoStaging();
            updateAutoShot(nowNs, canAutoShoot, aimReady, rpmReady, transferBall,
                    intakeBall, latchSettleSec, batchAimUsable, batchRpmUsable, autoControlsAllowed,
                    closedLatchSettled, stageDurationNs);
            return;
        }

        if (latchToggle) {
            manualLatchOpen = !manualLatchOpen;
            if (manualLatchOpen) {
                resetStaging();
            } else {
                stopLoading();
            }
        } else if (loadToggle) {
            loadingRequested = !loadingRequested;
            resetStaging();
        }
        if (manualLatchOpen) {
            boolean settled = openLatchAndCheckSettled(nowNs, latchSettleSec);
            intakeRunning = loadingRequested;
            transferRunning = loadingRequested && rpmReady && settled;
            status = !loadingRequested ? "Latch manually open; loading off"
                    : transferRunning ? "Latch manually open; intake and transfer running"
                    : !rpmReady ? "Intake running; transfer waiting for flywheel speed"
                    : "Intake running; transfer waiting for latch";
            return;
        }

        if (loadingRequested) {
            transferStaged |= transferBall;
            loadingFull |= transferStaged && intakeBall;
        }
        latchOpen = false;
        intakeRunning = loadingRequested && !loadingFull;
        transferRunning = intakeRunning && !transferStaged;
        status = transferRunning ? "Loading intake and transfer"
                : intakeRunning ? "Ball staged; loading intake"
                : loadingFull ? "Balls staged; open latch to feed or press Square to stop"
                : transferBall && intakeBall ? "Balls staged" : transferBall ? "Ball staged" : "Idle";
    }

    private void updateManualShot(long nowNs, boolean rpmReady, double latchSettleSec) {
        stopLoading();
        manualLatchOpen = false;
        if (shootReleased) {
            shootReleased = false;
            shotActive = true;
            shotStartedNs = nowNs;
            latchOpen = false;
        }
        if (!shotActive || nowNs - shotStartedNs >= MAX_SHOT_NS) {
            shotActive = false;
            latchOpen = false;
            status = "Release shoot button to start another shot";
        } else if (!rpmReady) {
            latchOpen = false;
            status = "Waiting for both shooter motors at speed";
        } else if (!Double.isFinite(latchSettleSec) || latchSettleSec < 0) {
            latchOpen = false;
            status = "Invalid latch settling time";
        } else {
            transferRunning = openLatchAndCheckSettled(nowNs, latchSettleSec);
            intakeRunning = transferRunning;
            status = transferRunning ? "Feeding while shoot is held" : "Waiting for latch to open";
        }
    }

    private void updateAutoShot(long nowNs, boolean canAutoShoot, boolean aimReady, boolean rpmReady,
                                boolean transferBall, boolean intakeBall, double latchSettleSec,
                                boolean batchAimUsable, boolean batchRpmUsable, boolean autoControlsAllowed,
                                boolean closedLatchSettled, double stageDurationNs) {
        if (!autoControlsAllowed || (!canAutoShoot && !fedWithOpenLatch)) {
            resetAutoStaging();
            status = "Auto armed; waiting for odometry or manual controls";
            return;
        }
        if (!Double.isFinite(latchSettleSec) || latchSettleSec < 0) {
            closeAutoLatch();
            status = "Auto armed; invalid latch settling time";
            return;
        }
        if (fedWithOpenLatch) {
            updateOpenSensorlessLatch(nowNs, canAutoShoot, aimReady, rpmReady, batchAimUsable, batchRpmUsable);
            return;
        }
        if (!aimReady) {
            stageAutoBalls(nowNs, transferBall, intakeBall, closedLatchSettled,
                    stageDurationNs, "Auto armed; waiting for aim");
            return;
        }
        if (latchOpen && (!rpmReady || autoRpmRecovering)) {
            if (!autoRpmRecovering) {
                autoRpmRecovering = true;
                autoRpmRecoveryStartedNs = nowNs;
                emptyWhileFeeding = false;
            }
            if (nowNs - autoRpmRecoveryStartedNs >= AUTO_RPM_RECOVERY_NS) {
                stageAutoBalls(nowNs, transferBall, intakeBall, closedLatchSettled, stageDurationNs,
                        "Auto armed; waiting for flywheel speed");
                return;
            }
            if (!rpmReady) {
                status = "Auto feed paused; recovering flywheel speed";
                return;
            }
            autoRpmRecovering = false;
        }
        boolean staged = ballSensorsPresent ? transferBall
                : closedLatchSettled && timedLoadingFinished(nowNs, stageDurationNs);
        if (!rpmReady || (!latchOpen && !staged)) {
            stageAutoBalls(nowNs, transferBall, intakeBall, closedLatchSettled, stageDurationNs,
                    !rpmReady ? "Auto armed; waiting for flywheel speed"
                    : ballSensorsPresent ? "Auto armed; loading ball" : "Auto armed; timed loading");
            return;
        }
        if (!openLatchAndCheckSettled(nowNs, latchSettleSec)) {
            status = "Auto armed; waiting for latch to open";
            return;
        }
        if (!ballSensorsPresent) {
            sensorlessBatchStartedNs = nowNs;
            fedWithOpenLatch = true;
        } else if (transferBall || intakeBall) {
            emptyWhileFeeding = false;
        } else if (!emptyWhileFeeding) {
            emptyWhileFeeding = true;
            emptySinceNs = nowNs;
        } else if (nowNs - emptySinceNs >= AUTO_CLEAR_NS) {
            stageAutoBalls(nowNs, false, false, closedLatchSettled,
                    stageDurationNs, "Auto armed; loading next ball");
            return;
        }
        runAutoFeed();
    }

    private void updateOpenSensorlessLatch(long nowNs, boolean canAutoShoot, boolean aimReady, boolean rpmReady,
                                           boolean batchAimUsable, boolean batchRpmUsable) {
        boolean aimUsable = canAutoShoot && batchAimUsable;
        if (isTimedBatchRunning() && aimUsable && batchRpmUsable
                && nowNs - sensorlessBatchStartedNs < SENSORLESS_BATCH_NS) {
            runAutoFeed();
            return;
        }

        sensorlessBatchStartedNs = NOT_FEEDING;
        if (sensorlessRecoveryStartedNs != NOT_FEEDING
                && nowNs - sensorlessRecoveryStartedNs >= SENSORLESS_LATCH_RECOVERY_NS) {
            closeAutoLatch();
            status = "Auto paused; latch recovery expired";
            return;
        }
        if (aimUsable && aimReady && batchRpmUsable && rpmReady) {
            sensorlessBatchStartedNs = nowNs;
            sensorlessRecoveryStartedNs = NOT_FEEDING;
            autoRpmRecovering = false;
            runAutoFeed();
            return;
        }
        // Stop loading while the shot recovers. Keep the latch clear of a ball already passing through.
        if (sensorlessRecoveryStartedNs == NOT_FEEDING) sensorlessRecoveryStartedNs = nowNs;
        autoRpmRecovering = canAutoShoot && (!rpmReady || !batchRpmUsable);
        status = !canAutoShoot ? "Auto feed paused; waiting for odometry with latch open"
                : !aimUsable || !aimReady ? "Auto feed paused; recovering aim with latch open"
                : "Auto feed paused; recovering flywheel speed";
    }

    private void runAutoFeed() {
        transferRunning = true;
        intakeRunning = true;
        status = isTimedBatchRunning() ? "Auto feeding timed batch" : "Auto feeding";
    }

    private void stageAutoBalls(long nowNs, boolean transferBall, boolean intakeBall,
                                boolean closedLatchSettled, double stageDurationNs, String reason) {
        closeAutoLatch();
        if (ballSensorsPresent) {
            intakeRunning = !transferBall || !intakeBall;
            transferRunning = !transferBall;
        } else {
            intakeRunning = !timedLoadingFinished(nowNs, stageDurationNs);
            transferRunning = intakeRunning && closedLatchSettled;
            if (transferRunning && sensorlessStageStartedNs == NOT_STAGING) {
                sensorlessStageStartedNs = nowNs;
            }
        }
        status = reason;
    }

    private boolean timedLoadingFinished(long nowNs, double stageDurationNs) {
        return sensorlessStageStartedNs != NOT_STAGING
                && nowNs - sensorlessStageStartedNs >= stageDurationNs;
    }

    private void closeAutoLatch() {
        latchOpen = false;
        sensorlessBatchStartedNs = NOT_FEEDING;
        sensorlessRecoveryStartedNs = NOT_FEEDING;
        fedWithOpenLatch = false;
        emptyWhileFeeding = false;
        autoRpmRecovering = false;
    }

    private void resetAutoStaging() {
        closeAutoLatch();
        sensorlessStageStartedNs = NOT_STAGING;
    }

    private boolean openLatchAndCheckSettled(long nowNs, double latchSettleSec) {
        if (!latchOpen) {
            latchOpen = true;
            latchOpenedNs = nowNs;
        }
        return Double.isFinite(latchSettleSec) && latchSettleSec >= 0
                && nowNs - latchOpenedNs >= latchSettleSec * 1e9;
    }

    private void stopLoading() {
        loadingRequested = false;
        resetStaging();
    }

    private void resetStaging() {
        transferStaged = false;
        loadingFull = false;
    }

    private void stopAutoShot(String reason) {
        autoShotActive = false;
        resetAutoStaging();
        status = reason;
    }

    boolean isLatchOpen() { return latchOpen; }
    boolean isTransferRunning() { return transferRunning; }
    boolean isIntakeRunning() { return intakeRunning; }
    boolean isShotActive() { return shotActive; }
    boolean isAutoShotActive() { return autoShotActive; }
    boolean isTimedBatchRunning() { return sensorlessBatchStartedNs != NOT_FEEDING; }
    boolean hasFedWithOpenLatch() { return fedWithOpenLatch; }
    boolean isAutoRpmRecovering() { return autoRpmRecovering; }
    String getStatus() { return status; }
}
