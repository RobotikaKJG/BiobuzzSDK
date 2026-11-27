package org.firstinspires.ftc.teamcode.Subsystems.Drivebase;

import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.GamepadIndexValues;
import org.firstinspires.ftc.teamcode.Subsystems.SubsystemTrigger;

public class DrivebaseTrigger implements SubsystemTrigger {

    private static final GamepadIndexValues trigger = GamepadIndexValues.square;
    @Override
    public GamepadIndexValues getTrigger() {
        return trigger;
    }
}
