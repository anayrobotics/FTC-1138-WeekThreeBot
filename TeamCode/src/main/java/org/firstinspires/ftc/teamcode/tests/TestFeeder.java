package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Intake/indexer and transfer, separately, at 50%. Flywheel stays OFF.
 *   Right trigger  intake IN       Left trigger  intake OUT
 *   Right bumper   transfer toward flywheel      Left bumper  transfer backward
 * Checks: IN pulls balls in, transfer pushes toward the flywheel (else flip *_REVERSED).
 * Load 4 balls: do they stop at the transfer without jamming? Does OUT spit a NECTAR back out?
 */
@TeleOp(name = "Test 2b: Intake + Transfer", group = "Test")
public class TestFeeder extends OpMode {
    private Feeder feeder;
    private String error;

    @Override
    public void init() {
        try { feeder = new Feeder(hardwareMap); } catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void loop() {
        if (feeder == null) { telemetry.addData("FEEDER FAILED", error); telemetry.update(); return; }
        double in = gamepad1.right_trigger > 0.2 ? 0.5 : gamepad1.left_trigger > 0.2 ? -0.5 : 0;
        double tr = gamepad1.right_bumper ? 0.5 : gamepad1.left_bumper ? -0.5 : 0;
        feeder.testPowers(in, tr);
        telemetry.addData("Intake", "%.1f", in);
        telemetry.addData("Transfer", "%.1f", tr);
        telemetry.addLine("RT/LT intake in/out, RB/LB transfer fwd/back");
        telemetry.update();
    }

    @Override
    public void stop() { if (feeder != null) feeder.stop(); }
}
