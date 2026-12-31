package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Both TeleOpMain roles on gamepad 1. Hold the left stick button for slow drive.
 * Right stick X always turns the robot. Hold the right stick button and push
 * up to aim right or down to aim left. D-pad left centers, right toggles tracking.
 * All shooter controls and the ready rumble use gamepad 1.
 */
@TeleOp(name = "TeleOp One Driver", group = "Comp")
public class TeleOpOneDriver extends TeleOpMain {
    @Override
    protected boolean slowDrive() { return gamepad1.left_stick_button; }

    @Override
    protected Gamepad shooterPad() { return gamepad1; }

    @Override
    protected double turretStick() {
        // Ignore vertical drift while steering so turns don't cancel tracking.
        return gamepad1.right_stick_button ? -gamepad1.right_stick_y : 0;
    }

    @Override
    protected boolean centerTurret() { return gamepad1.dpad_left; }

    @Override
    protected boolean toggleTracking() { return gamepad1.dpad_right; }
}
