package org.firstinspires.ftc.teamcode.Subsystems.Outtake;

public class OuttakeConstants {
    public static boolean turretFixedForward = true;
    // Neutral turret servo position before applying the mechanical aiming trim.
    public static double turretStartPos = 0.5;
    // Mechanical aiming trim only; field-axis alignment belongs in the robot pose.
    // Rescaled angular units retain the established startup servo position.
    public static double turretAimOffsetDeg = 10.0 * (292.0 / 349.0);
    // Gate servo positions used during startup and ball feeding.
    public static double lockServoUnlockedPos = 0.138;
    public static double lockServoLockedPos = 0.34;

    public static double lockServoMinPos = Math.min(lockServoLockedPos, lockServoUnlockedPos);
    public static double lockServoMaxPos = Math.max(lockServoLockedPos, lockServoUnlockedPos);

    public static double turretServo1Mult = 1.0;
    public static double turretServo2Mult = 1.0;

    public static double turretServoMax = 0.9;
    public static double turretServoMin = 0.1;

    // Turret angle limits in robot coordinates.
    // Preserve the established servo stop positions while correcting the angle scale.
    public static double turretLimitRight = -135.0 * (292.0 / 349.0);
    public static double turretLimitLeft = 135.0 * (292.0 / 349.0);
    public static double turretGearRatio = 20.0 / 13.0;
    // Effective angle per servo-position unit, measured over the local pan sweep.
    // This is not a full-travel or mechanical-limit certification; see docs/turret-pan-mapping.json.
    public static double turretServoTravel = 292.0;

    // Positive turret angles command increasing servo positions.
    public static double turretDirection = 1.0;

    public static double getTurretStartPos() {
        return turretStartPos + turretAimOffsetDeg * turretDirection
                / (turretGearRatio * turretServoTravel);
    }

    public static double turretServoSlewPerSec = 1.8;
    public static double turretManualDegreesPerSecond = 30.0;

    public static double turretDeadZoneHysteresisDeg = 20.0;

    public static double turretServo1Max = turretServoMax * turretServo1Mult;
    public static double turretServo2Max = turretServoMax * turretServo2Mult;

    public static double turretServo1Min = turretServoMin * turretServo1Mult;
    public static double turretServo2Min = turretServoMin * turretServo2Mult;

    public static double maxDistance = 98.43;
    public static double minDistance = 53.94;

    public static double oneBallWait = 0.15;
    // Delay in AutoCycleShootLogic.activate(), BEFORE the state machine reaches
    // turnTransfer. The latch is still locked here, so this is not latch travel time.
    public static double servoOpenWait = 0.15;

    // Latch travel time: AutoCycleShootControl.turnTransfer unlocks the latch and starts
    // the transfer in the same tick, so the transfer used to push balls into a latch that
    // had not moved yet. Hold the intake/transfer this long after the unlock command.
    // Diagnostic value — far longer than servo travel should need. If it still jams at
    // 2 s the cause is not timing (check latch command / position limits / binding).
    public static double latchOpenSettleSec = 0.2;
    public static double deactivateAfter = 0.3;

    // TeleOp auto-finish for a shot: feed until both ball sensors have read empty
    // CONTINUOUSLY for shootClearHoldSec (so the brief gaps while a ball is in transit
    // between the sensors don't end the shot early — that cut the 3rd ball — and the
    // last ball has time to launch), or until the max feed time as a safety fallback,
    // then stop and close the gate. Biased toward firing all 3 (over-feed a hair rather
    // than cut a ball): raise shootClearHoldSec if a ball is ever left unfired.
    public static double shootFeedMinSec = 0.15;    // ignore "empty" in the first moments
    public static double shootClearHoldSec = 0.5;   // queue must stay empty this long to stop
    public static double shootFeedMaxSec = 3.5;     // hard cap (jam / sensor failure)

    // Transfer feed gating (TeleOp), ticks/s:
    // Arm from the slower flywheel at the configured target fraction.
    // After each speed drop, pause feeding until armed speed minus the resume margin.
    // Cap the armed speed at the target and re-arm when the target changes.
    // Commanded target is often unreachable (e.g. 3600 cmd / ~3400 cruise); settle
    // frac lets us arm on real cruise instead of blocking forever at 98% of target.
    public static double feedArmTargetFrac = 0.98;      // preferred: this close to target to arm
    public static double feedArmSettleFrac = 0.90;      // fallback: arm on actual cruise ≥ this × target
    public static double feedFirstDropTicks = 80;       // ~170 RPM dip pauses feeding
    public static double feedResumeMarginTicks = 40;    // ~85 RPM below armed speed resumes feeding

    // Close-mode recovery: slam to +100% power as soon as we're a little under
    // target (shot dip), and stay there until nearly back — not wait for ~214 RPM.
    public static double recoverEnterTicks = 25;        // ~54 RPM under → full power
    public static double recoverExitTicks = 35;         // stay at 100% until within ~75 RPM

    public static double resetWait = 100.0;

    // Close family +1% vs prior tune (1680 / 1600 / 1800 / 3400 RPM floor).
    public static double outtakeSpeedCloseClose = 1616;
    public static double outtakeSpeedFar = 2190;
    // Shared forward flywheel speed for both TeleOps and autonomous, in actual RPM.
    public static volatile double outtakeRpm = 3175.0;
    public static double outtakeSpeedClose = 1450;
    public static double outtakeSpeedCloseFar = 1818;

    // Close-mode distance→velocity (ticks/s). Anchored at the empirically tuned
    // 275 cm / outtakeSpeedClose shot; closer uses v = v0 * sqrt(d/d0), clamped.
    // Beyond closeMaxDistanceCm, forwardFar / far toggle owns long shots.
    public static double closeCalDistanceCm = 275.0;
    public static double closeCalTicks = outtakeSpeedClose; // 1697
    public static double closeMinDistanceCm = 140.0;
    public static double closeMaxDistanceCm = 290.0; // small margin past calibration
    // Floor at ~3434 RPM (3400×1.01; 28 PPR → ticks/s = RPM * 28/60).
    public static double closeMinTicks = 1603; // 3434 * 28 / 60
    public static double closeMaxTicks = outtakeSpeedClose;

    // Localizer under-reads goal range vs tape (~260 shown when ~270 true).
    // Applied to close RPM curve and shooter-log `d` (dashboard).
    public static double goalDistanceOffsetCm = 10.0;

    /** Raw localizer inches → corrected inches (negative / invalid unchanged). */
    public static double correctedDistanceInches(double rawInches) {
        if (rawInches < 0 || Double.isNaN(rawInches)) return rawInches;
        return rawInches + goalDistanceOffsetCm / 2.54;
    }

    public static double farShootingThreshold = 2300;
    public static double targetSpeedThreshold = 0.02;

}
