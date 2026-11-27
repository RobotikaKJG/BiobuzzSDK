package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.EdgeDetection;
import org.firstinspires.ftc.teamcode.Main.Alliance;
import org.firstinspires.ftc.teamcode.HardwareInterface.Gamepad.GamepadIndexValues;
import org.firstinspires.ftc.teamcode.Main.GlobalVariables;

import java.util.function.BooleanSupplier;

public class SelectStartVariables {
    Gamepad gamepad1;
    Gamepad currentGamepad1 = new Gamepad();
    Gamepad prevGamepad1 = new Gamepad();
    Telemetry telemetry;
    EdgeDetection edgeDetection;
    private boolean risingTriangleEdge;
    private boolean risingSquareEdge;
    private final BooleanSupplier selectionAllowed;
    private boolean selectionComplete;

    public SelectStartVariables(Gamepad gamepad1, Telemetry telemetry) {
        this(gamepad1, telemetry, () -> true);
    }

    public SelectStartVariables(Gamepad gamepad1, Telemetry telemetry, BooleanSupplier selectionAllowed) {
        this.gamepad1 = gamepad1;
        this.telemetry = telemetry;
        this.selectionAllowed = selectionAllowed;
        currentGamepad1.copy(this.gamepad1);
        edgeDetection = new EdgeDetection();
        if (!selectAlliance() || !selectionAllowed.getAsBoolean()) return;
        GlobalVariables.autonomousMode = AutonomousMode.checkPath;
        selectionComplete = true;
    }

    public boolean isSelectionComplete() {
        return selectionComplete;
    }

    private boolean selectAlliance() {
        risingTriangleEdge = false;
        risingSquareEdge = false;
        while (!risingTriangleEdge && !risingSquareEdge) {
            if (!selectionAllowed.getAsBoolean()) return false;
            calculateGamepadValues();

            telemetry.addLine("Press triangle for RED, press square for BLUE");
            telemetry.update();
            if (!selectionAllowed.getAsBoolean()) return false;
            if (risingTriangleEdge)
                GlobalVariables.alliance = Alliance.Red;
            if (risingSquareEdge)
                GlobalVariables.alliance = Alliance.Blue;

        }
        return true;
    }

    private void calculateGamepadValues() {
        prevGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
        edgeDetection.refreshGamepadIndex(currentGamepad1, prevGamepad1);
        risingTriangleEdge = edgeDetection.rising(GamepadIndexValues.triangle);
        risingSquareEdge = edgeDetection.rising(GamepadIndexValues.square);
    }
}
