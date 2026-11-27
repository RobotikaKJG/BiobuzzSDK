package org.firstinspires.ftc.teamcode.Main;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Automatic goal aiming and shooting; requires AutomaticShootConfig calibration. */
@TeleOp(name = "Automatic Red TeleOp", group = "Automatic shooting")
public class AutomaticRedTeleOp extends GeneralRedTeleOp {
    @Override
    protected boolean automaticShootingEnabled() { return true; }
}
