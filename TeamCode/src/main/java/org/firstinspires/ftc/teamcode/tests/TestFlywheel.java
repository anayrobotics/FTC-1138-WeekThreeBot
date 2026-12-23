package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.util.Button;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Flywheel only. Use it to check direction and to TUNE the RPM presets.
 *   A / B / Y   CLOSE / MID / FAR preset      X   off
 *   Dpad up/down  +/-100 rpm (copy the number that scores into RobotConstants)
 *   Hold LEFT BUMPER   raw 100% power: shows the real max rpm (should be ~5000-6000)
 * Checks:
 *   - spins so a ball would launch OUT (else flip FLYWHEEL_REVERSED)
 *   - "actual" follows "target" within a second or two and stays READY
 *   - rpm reads 0 while it clearly spins = encoder cable unplugged / wrong port
 *   - "Lowest since READY" = how far a shot drops the rpm (feed a ball by hand).
 *     Starts once READY for 1 s; any button resets it.
 */
@TeleOp(name = "Test 2a: Flywheel", group = "Test")
public class TestFlywheel extends OpMode {
    private Flywheel fw;
    private String error;
    private final Button a = new Button(), b = new Button(), y = new Button(), x = new Button(),
            up = new Button(), down = new Button();
    private double target = 0, peak = 0, minSinceReady = Double.NaN; // NaN until settled
    private final ElapsedTime readyFor = new ElapsedTime();

    @Override
    public void init() {
        try { fw = new Flywheel(hardwareMap); } catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void loop() {
        if (fw == null) { telemetry.addData("FLYWHEEL FAILED", error); telemetry.update(); return; }
        if (a.pressed(gamepad1.a)) target = RPM_CLOSE;
        if (b.pressed(gamepad1.b)) target = RPM_MID;
        if (y.pressed(gamepad1.y)) target = RPM_FAR;
        if (x.pressed(gamepad1.x)) target = 0;
        if (up.pressed(gamepad1.dpad_up)) target = Math.min(FLYWHEEL_MAX_RPM, target + RPM_TRIM_STEP);
        if (down.pressed(gamepad1.dpad_down)) target = Math.max(0, target - RPM_TRIM_STEP);

        if (gamepad1.left_bumper) fw.testPower(1.0);
        else fw.setTargetRpm(target);
        if (gamepad1.left_bumper || gamepad1.a || gamepad1.b || gamepad1.y || gamepad1.x
                || gamepad1.dpad_up || gamepad1.dpad_down) { minSinceReady = Double.NaN; readyFor.reset(); }

        double rpm = fw.getRpm();
        peak = Math.max(peak, rpm);
        if (!Double.isNaN(minSinceReady)) minSinceReady = Math.min(minSinceReady, rpm);
        else if (!fw.atSpeed()) readyFor.reset();
        else if (readyFor.seconds() > 1) minSinceReady = rpm; // settled: later drops are shots, not spin-up

        telemetry.addData("Target", "%.0f rpm", gamepad1.left_bumper ? -1 : target);
        telemetry.addData("Actual", "%.0f rpm  %s", rpm, fw.atSpeed() ? "READY" : "");
        telemetry.addData("Peak seen", "%.0f rpm", peak);
        telemetry.addData("Lowest since READY", Double.isNaN(minSinceReady) ? "-"
                : String.format("%.0f rpm (shot dip)", minSinceReady));
        if (fw.encoderSuspect()) telemetry.addLine("!! ENCODER READS ~0: check encoder cable / port");
        telemetry.addLine("A/B/Y presets, X off, dpad +/-100, hold LB = 100% power");
        telemetry.update();
    }

    @Override
    public void stop() { if (fw != null) fw.stop(); }
}
