package org.firstinspires.ftc.teamcode.Main;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Automatic goal aiming and shooting; requires AutomaticShootConfig calibration. */
@TeleOp(name = "Automatic Blue TeleOp", group = "Automatic shooting")
public class AutomaticBlueTeleOp extends GeneralBlueTeleOp {
    @Override
    protected boolean automaticShootingEnabled() { return true; }
}
