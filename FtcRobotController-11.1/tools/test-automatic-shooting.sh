#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
classes_dir=$(mktemp -d "${TMPDIR:-/tmp}/automatic-shoot-tests.XXXXXX")
trap 'rm -rf "$classes_dir"' EXIT
source_root=TeamCode/src/main/java/org/firstinspires/ftc/teamcode

javac -d "$classes_dir" \
    "$source_root/Subsystems/Outtake/AutomaticShoot/AutomaticShootConfig.java" \
    "$source_root/Subsystems/Outtake/AutomaticShoot/ShotSolver.java" \
    "$source_root/HardwareInterface/Sensor/GoalTargetTracker.java" \
    "$source_root/HardwareInterface/Sensor/GoalVisionFrameTracker.java" \
    "$source_root/HardwareInterface/Sensor/GoalCameraCalibration.java" \
    "$source_root/HardwareInterface/Sensor/GoalCameraPreview.java" \
    "$source_root/HardwareInterface/Sensor/GoalVisionCalibration.java" \
    "$source_root/HardwareInterface/Sensor/GoalTurretAngleHistory.java" \
    "$source_root/Subsystems/Outtake/TurretServo/TurretSweepMeasurement.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationAim.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationAimGate.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationHeadingHistory.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationManualFeed.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationMovingAim.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationMovingShot.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationFieldGoal.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationPoseHistory.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationTracking.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationRpmGate.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationRpmTrim.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationShotRange.java" \
    "$source_root/Main/ManualOpModes/TurretCalibrationStillness.java" \
    tools/tests/ShotSolverTest.java \
    tools/tests/TurretSweepMeasurementTest.java \
    tools/tests/TurretCalibrationControlsTest.java \
    tools/tests/TurretCalibrationAimGateTest.java \
    tools/tests/TurretCalibrationHeadingHistoryTest.java \
    tools/tests/TurretCalibrationMovingAimTest.java \
    tools/tests/TurretCalibrationMovingShotTest.java \
    tools/tests/TurretCalibrationFieldGoalTest.java \
    tools/tests/TurretCalibrationPoseHistoryTest.java \
    tools/tests/TurretCalibrationTrackingTest.java \
    tools/tests/TurretCalibrationRpmGateTest.java \
    tools/tests/TurretCalibrationRpmTrimTest.java \
    tools/tests/TurretCalibrationShotRangeTest.java \
    tools/tests/TurretCalibrationStillnessTest.java \
    TeamCode/src/test/java/org/firstinspires/ftc/teamcode/HardwareInterface/Sensor/GoalVisionRegressionTest.java \
    TeamCode/src/test/java/org/firstinspires/ftc/teamcode/HardwareInterface/Sensor/GoalCameraRegressionTest.java \
    TeamCode/src/test/java/org/firstinspires/ftc/teamcode/HardwareInterface/Sensor/GoalCameraPreviewRegressionTest.java
java -cp "$classes_dir" ShotSolverTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalVisionRegressionTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalCameraRegressionTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.GoalCameraPreviewRegressionTest
java -cp "$classes_dir" TurretSweepMeasurementTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationControlsTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationAimGateTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationHeadingHistoryTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationMovingAimTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationMovingShotTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationFieldGoalTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationPoseHistoryTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationTrackingTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationRpmGateTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationRpmTrimTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationShotRangeTest
java -cp "$classes_dir" org.firstinspires.ftc.teamcode.Main.ManualOpModes.TurretCalibrationStillnessTest
python3 tools/tests/test_automatic_shoot_integration.py
python3 tools/tests/test_turret_angle_feedback.py
