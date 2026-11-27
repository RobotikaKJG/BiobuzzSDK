package org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

/** Creates calibrated physical turret-bearing feedback from an optional analog sensor. */
public final class TurretAngleFeedback {
    private TurretAngleFeedback() {}

    /**
     * Returns null while feedback is disabled. When enabled, configuration errors
     * fail during initialization; transient invalid readings return NaN.
     *
     * <p>The supplied bearing is in robot-relative physical degrees, normalized
     * to [-180, 180], with zero pointing the shooter straight robot-forward and
     * positive angles counterclockwise. It contains no servo-command aiming trim.
     * Calibration is captured here; restart the OpMode after changing it.</p>
     */
    public static DoubleSupplier create(HardwareMap map) {
        if (!TurretAngleFeedbackConfig.enabled) return null;

        String name = TurretAngleFeedbackConfig.hardwareName;
        double zero = TurretAngleFeedbackConfig.zeroVoltage;
        double degreesPerVolt = TurretAngleFeedbackConfig.degreesPerVolt;
        double minimum = TurretAngleFeedbackConfig.minimumVoltage;
        if (map == null) {
            throw new IllegalArgumentException("Turret angle feedback requires a hardware map");
        }
        if (name == null || name.trim().isEmpty()) {
            throw new IllegalArgumentException("Set TurretAngleFeedbackConfig.hardwareName before enabling feedback");
        }
        if (!Double.isFinite(zero) || !Double.isFinite(degreesPerVolt) || degreesPerVolt == 0
                || !Double.isFinite(minimum) || minimum < 0) {
            throw new IllegalArgumentException("Turret angle feedback requires measured zeroVoltage, nonzero degreesPerVolt and valid minimumVoltage");
        }

        AnalogInput input = map.get(AnalogInput.class, name.trim());
        double maximum = input.getMaxVoltage();
        if (!Double.isFinite(maximum) || maximum <= minimum || zero < minimum || zero > maximum) {
            throw new IllegalArgumentException("Turret angle feedback zeroVoltage must lie within the sensor's valid voltage range");
        }

        return () -> {
            final double voltage;
            try {
                voltage = input.getVoltage();
            } catch (RuntimeException unavailable) {
                return Double.NaN;
            }
            if (!Double.isFinite(voltage) || voltage < minimum || voltage > maximum) {
                return Double.NaN;
            }
            double degrees = (voltage - zero) * degreesPerVolt;
            if (!Double.isFinite(degrees)) return Double.NaN;
            double wrapped = degrees % 360.0;
            if (wrapped > 180.0) wrapped -= 360.0;
            if (wrapped < -180.0) wrapped += 360.0;
            return wrapped;
        };
    }
}
