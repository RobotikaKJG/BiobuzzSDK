#!/usr/bin/env python3
"""Exercise production analog feedback using minimal host-side FTC SDK stubs."""

from pathlib import Path
import subprocess
import tempfile
from textwrap import dedent


REPOSITORY = Path(__file__).resolve().parents[2]
SOURCE = (
    REPOSITORY
    / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Outtake/TurretServo"
)

STUBS = {
    "com/qualcomm/robotcore/hardware/AnalogInput.java": """
        package com.qualcomm.robotcore.hardware;
        public final class AnalogInput {
            public double voltage = 1.5;
            public double maximum = 3.3;
            public boolean fail;
            public double getMaxVoltage() { return maximum; }
            public double getVoltage() {
                if (fail) throw new IllegalStateException("simulated read failure");
                return voltage;
            }
        }
    """,
    "com/qualcomm/robotcore/hardware/HardwareMap.java": """
        package com.qualcomm.robotcore.hardware;
        public final class HardwareMap {
            public final AnalogInput sensor = new AnalogInput();
            public <T> T get(Class<T> type, String name) {
                if (!name.equals("angle")) throw new IllegalArgumentException("unknown device");
                return type.cast(sensor);
            }
        }
    """,
    "FeedbackTest.java": """
        import java.util.function.DoubleSupplier;
        import com.qualcomm.robotcore.hardware.HardwareMap;
        import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretAngleFeedback;
        import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretAngleFeedbackConfig;

        public final class FeedbackTest {
            private static int checks;

            private static void check(boolean result, String description) {
                checks++;
                if (!result) throw new AssertionError(description);
            }

            private static void invalid(Runnable action, String description) {
                boolean thrown = false;
                try { action.run(); }
                catch (IllegalArgumentException expected) { thrown = true; }
                check(thrown, description);
            }

            public static void main(String[] args) {
                check(TurretAngleFeedback.create(null) == null,
                        "disabled feedback requires no hardware");
                TurretAngleFeedbackConfig.enabled = true;
                HardwareMap map = new HardwareMap();
                invalid(() -> TurretAngleFeedback.create(map), "empty hardware name rejected");
                TurretAngleFeedbackConfig.hardwareName = "angle";
                invalid(() -> TurretAngleFeedback.create(map), "unmeasured calibration rejected");
                TurretAngleFeedbackConfig.zeroVoltage = 1.5;
                TurretAngleFeedbackConfig.degreesPerVolt = 180;
                DoubleSupplier feedback = TurretAngleFeedback.create(map);
                check(feedback.getAsDouble() == 0, "physical robot-forward is zero degrees");
                map.sensor.voltage = 2;
                check(feedback.getAsDouble() == 90, "positive conversion");
                map.sensor.voltage = 1;
                check(feedback.getAsDouble() == -90, "negative conversion");
                map.sensor.voltage = 3;
                check(feedback.getAsDouble() == -90, "bearing normalized into physical angle range");
                map.sensor.voltage = Double.NaN;
                check(Double.isNaN(feedback.getAsDouble()), "NaN voltage blocks feedback");
                map.sensor.voltage = -.01;
                check(Double.isNaN(feedback.getAsDouble()), "voltage below zero blocked");
                map.sensor.voltage = 3.31;
                check(Double.isNaN(feedback.getAsDouble()), "voltage above device range blocked");
                map.sensor.voltage = 2;
                map.sensor.fail = true;
                check(Double.isNaN(feedback.getAsDouble()), "hardware read failure blocks feedback");
                map.sensor.fail = false;
                TurretAngleFeedbackConfig.degreesPerVolt = -180;
                check(TurretAngleFeedback.create(map).getAsDouble() == -90,
                        "calibrated negative sensor direction supported");
                TurretAngleFeedbackConfig.zeroVoltage = 3.4;
                invalid(() -> TurretAngleFeedback.create(map), "zero outside device voltage range rejected");
                TurretAngleFeedbackConfig.zeroVoltage = 1.5;
                TurretAngleFeedbackConfig.degreesPerVolt = 0;
                invalid(() -> TurretAngleFeedback.create(map), "zero scale rejected");
                TurretAngleFeedbackConfig.degreesPerVolt = 180;
                TurretAngleFeedbackConfig.minimumVoltage = -.1;
                invalid(() -> TurretAngleFeedback.create(map), "negative minimum voltage rejected");
                TurretAngleFeedbackConfig.minimumVoltage = 0;
                map.sensor.maximum = Double.NaN;
                invalid(() -> TurretAngleFeedback.create(map), "unknown device voltage range rejected");
                System.out.println("TurretAngleFeedback: " + checks + " checks passed");
            }
        }
    """,
}


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="turret-feedback-tests-") as directory:
        temporary = Path(directory)
        sources = []
        for relative, contents in STUBS.items():
            path = temporary / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(dedent(contents).strip() + "\n", encoding="utf-8")
            sources.append(path)
        sources.extend(
            SOURCE / name
            for name in ("TurretAngleFeedback.java", "TurretAngleFeedbackConfig.java")
        )
        subprocess.run(
            ["javac", "-d", str(temporary), *(str(path) for path in sources)], check=True
        )
        subprocess.run(["java", "-cp", str(temporary), "FeedbackTest"], check=True)


if __name__ == "__main__":
    main()
