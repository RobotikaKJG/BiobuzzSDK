package org.firstinspires.ftc.teamcode.Subsystems.Control;

import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.GamepadIndexValues;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.EdgeDetection;
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.MotorControl;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.SensorControl;
//import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadDown.DpadDownLogic;
//import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadLeft.DpadLeftLogic;
//import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadRight.DpadRightLogic;
//import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadUp.DpadUpLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadRight.DpadRightLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.DpadUp.DpadUpLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.LeftBumper.LeftBumperLogic;
//import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.LeftTrigger.LeftTriggerLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.LeftTrigger.LeftTriggerLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.RightTrigger.RightTriggerLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons.RightBumper.RightBumperLogic;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons._Gamepad2.DpadDownG2.DpadDownLogicG2;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons._Gamepad2.DpadLeftG2.DpadLeftLogicG2;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons._Gamepad2.DpadRightG2.DpadRightLogicG2;
import org.firstinspires.ftc.teamcode.Subsystems.Control.Buttons._Gamepad2.DpadUpG2.DpadUpLogicG2;


import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.TurretServoControl;


public class ButtonControl {
    private final EdgeDetection edgeDetection;
    private final RightTriggerLogic rightTriggerLogic = new RightTriggerLogic();
    private final RightBumperLogic rightBumperLogic = new RightBumperLogic();
    private final LeftTriggerLogic leftTriggerLogic = new LeftTriggerLogic();
    private final LeftBumperLogic leftBumperLogic;
    private final DpadRightLogic dpadRightLogic = new DpadRightLogic();
//    private final DpadDownLogic dpadDownLogic = new DpadDownLogic();
    private final DpadUpLogic dpadUpLogic = new DpadUpLogic();
//    private final DpadLeftLogic dpadLeftLogic = new DpadLeftLogic();
    
    private final DpadRightLogicG2 dpadRightLogicG2;
    private final DpadUpLogicG2 dpadUpLogicG2;
    private final DpadDownLogicG2 dpadDownLogicG2;
    private final DpadLeftLogicG2 dpadLeftLogicG2;

    public ButtonControl(EdgeDetection edgeDetection, SensorControl sensorControl, MotorControl motorControl, TurretServoControl turretServoControl) {
        this.edgeDetection = edgeDetection;
        this.leftBumperLogic = new LeftBumperLogic(motorControl);

        this.dpadRightLogicG2 = new DpadRightLogicG2(turretServoControl);
        this.dpadUpLogicG2 = new DpadUpLogicG2(turretServoControl);
        this.dpadDownLogicG2 = new DpadDownLogicG2(turretServoControl);
        this.dpadLeftLogicG2 = new DpadLeftLogicG2(turretServoControl);
    }

    public void update() {
        update(false);
    }

    public void update(boolean automaticShooting) {
        updateLogic(automaticShooting);
    }

    private void updateLogic(boolean automaticShooting){

        if(!automaticShooting && edgeDetection.rising(GamepadIndexValues.dpadRight))
            dpadRightLogic.update();
//
//        if(edgeDetection.rising(GamepadIndexValues.dpadDown))
//            dpadDownLogic.update();

        if(edgeDetection.rising(GamepadIndexValues.rightTrigger))
            rightTriggerLogic.update();

        if(edgeDetection.rising(GamepadIndexValues.rightBumper))
            rightBumperLogic.update();

        if(!automaticShooting && edgeDetection.rising(GamepadIndexValues.leftTrigger))
            leftTriggerLogic.update();

        if(!automaticShooting && edgeDetection.rising(GamepadIndexValues.leftBumper))
            leftBumperLogic.update();

        if(!automaticShooting && edgeDetection.rising(GamepadIndexValues.dpadUp))
            dpadUpLogic.update();

//        if(edgeDetection.rising(GamepadIndexValues.dpadLeft))
//            dpadLeftLogic.update();
        
        if(edgeDetection.risingG2(GamepadIndexValues.dpadUp))
            dpadUpLogicG2.update();
        
        if(edgeDetection.risingG2(GamepadIndexValues.dpadDown))
            dpadDownLogicG2.update();
        
        if(edgeDetection.risingG2(GamepadIndexValues.dpadLeft))
            dpadLeftLogicG2.update();
        
        if(edgeDetection.risingG2(GamepadIndexValues.dpadRight))
            dpadRightLogicG2.update();
        
    }
}
