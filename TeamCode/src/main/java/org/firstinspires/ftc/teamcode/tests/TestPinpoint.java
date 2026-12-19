package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * No motors run. PUSH the robot by hand.
 *   Push forward 24"  -> X goes UP by ~24      (else flip PINPOINT_X_REVERSED)
 *   Push left 24"     -> Y goes UP by ~24      (else flip PINPOINT_Y_REVERSED)
 *   Rotate CCW 90 deg -> heading goes UP by ~90
 *   Status must say READY. A = reset (robot still).
 */
@TeleOp(name = "Test 1b: Pinpoint", group = "Test")
public class TestPinpoint extends OpMode {
    private Odometry odo;
    private String error = null;

    @Override
    public void init() {
        try { odo = new Odometry(hardwareMap); odo.resetAll(); }
        catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void init_loop() { loop(); }

    @Override
    public void loop() {
        if (odo == null) {
            telemetry.addData("PINPOINT FAILED", error);
            telemetry.update();
            return;
        }
        if (gamepad1.a) odo.resetAll();
        odo.update();
        telemetry.addData("Status", odo.status());
        telemetry.addData("X  (push fwd -> UP)", "%.2f in", odo.xIn());
        telemetry.addData("Y  (push left -> UP)", "%.2f in", odo.yIn());
        telemetry.addData("Heading (CCW -> UP)", "%.1f deg", odo.headingDeg());
        telemetry.addLine("A = reset (keep robot still)");
        telemetry.update();
    }
}
