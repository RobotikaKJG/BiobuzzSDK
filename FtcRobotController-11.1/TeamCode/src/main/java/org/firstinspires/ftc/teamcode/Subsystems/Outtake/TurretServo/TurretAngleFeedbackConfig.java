package org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo;

/** Optional, measured calibration for an analog turret-angle sensor. */
public final class TurretAngleFeedbackConfig {
    private TurretAngleFeedbackConfig() {}

    public static volatile boolean enabled = false;
    public static volatile String hardwareName = "";

    /** Sensor voltage when the physical shooter points straight forward on the robot. */
    public static volatile double zeroVoltage = Double.NaN;

    /**
     * Physical turret degrees per sensor volt, including any gearing.
     * Positive physical angles turn counterclockwise viewed from above; choose
     * the sign from measured turret motion rather than servo command direction.
     */
    public static volatile double degreesPerVolt = Double.NaN;

    /** Lowest valid sensor voltage; the device's getMaxVoltage() is the upper bound. */
    public static volatile double minimumVoltage = 0.0;
}
