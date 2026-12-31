package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Test;

public class TeleOpOneDriverTest {
    @Test public void heldPresetsStayOffUntilReleasedAndPressedAgain() {
        TeleOpOneDriver op = new TeleOpOneDriver();
        Gamepad pad = new Gamepad();
        pad.a = pad.b = pad.y = true;
        op.syncFlywheelPresets(pad);
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.a = pad.b = pad.y = false;
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.a = true;
        assertEquals(RPM_CLOSE, op.flywheelTargetRpm(pad, 0), 0);
        pad.b = true;
        assertEquals(RPM_MID, op.flywheelTargetRpm(pad, RPM_CLOSE), 0);
        pad.y = true;
        assertEquals(RPM_FAR, op.flywheelTargetRpm(pad, RPM_MID), 0);
        pad.x = true;
        assertEquals(0, op.flywheelTargetRpm(pad, RPM_FAR), 0);
    }

    @Test public void freshPresetWorksOnFirstLoopEvenWithAnotherHeldAtStart() {
        TeleOpOneDriver op = new TeleOpOneDriver();
        Gamepad pad = new Gamepad();
        pad.a = true;
        op.syncFlywheelPresets(pad);
        pad.b = true;
        assertEquals(RPM_MID, op.flywheelTargetRpm(pad, 0), 0);
    }

    @Test public void assigningGamepadDoesNotSpinUpFlywheel() {
        TeleOpOneDriver op = new TeleOpOneDriver();
        Gamepad pad = new Gamepad();
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.start = pad.a = true;
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.start = false;
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.a = false;
        assertEquals(0, op.flywheelTargetRpm(pad, 0), 0);
        pad.a = true;
        assertEquals(RPM_CLOSE, op.flywheelTargetRpm(pad, 0), 0);
    }

    @Test public void shootingAndSteeringDoNotActivateSlowDriveOrTurret() {
        TeleOpOneDriver op = new TeleOpOneDriver();
        Gamepad pad = op.gamepad1 = new Gamepad();
        assertSame(pad, op.shooterPad());
        pad.right_bumper = pad.back = pad.options = true;
        pad.right_stick_x = 1;
        pad.right_stick_y = -0.5f;
        assertFalse(op.slowDrive());
        assertFalse(op.centerTurret());
        assertFalse(op.toggleTracking());
        assertEquals(0, op.turretStick(), 0);

        pad.left_stick_button = pad.right_stick_button = true;
        assertTrue(op.slowDrive());
        assertEquals(0.5, op.turretStick(), 0);
        pad.right_stick_y = 1;
        assertEquals(-1, op.turretStick(), 0);
        pad.dpad_left = true;
        assertTrue(op.centerTurret());
        assertFalse(op.toggleTracking());
        pad.dpad_left = false;
        pad.dpad_right = true;
        assertTrue(op.toggleTracking());
        assertFalse(op.centerTurret());
    }

    @Test public void trackingMatchesTwoDriverModes() {
        assertNull(new TeleOpOneDriver().red());
        assertEquals(new TeleOpRed().red(), new TeleOpOneDriverRed().red());
        assertEquals(new TeleOpBlue().red(), new TeleOpOneDriverBlue().red());
    }
}
