package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Robot on blocks or on the floor with space. Hold one button at a time:
 *   A = frontLeft  B = frontRight  X = backLeft  Y = backRight   (30% power)
 * EVERY wheel must roll the robot FORWARD. If one doesn't, flip its *_REVERSED in RobotConstants.
 * Wrong wheel spinning = cable in the wrong port or config name swapped.
 * Then: left stick Y alone should drive straight forward (robot-centric, no sensors involved).
 */
@TeleOp(name = "Test 1a: Drive Motors", group = "Test")
public class TestDriveMotors extends OpMode {
    private MecanumDrive drive;
    private String error = null;

    @Override
    public void init() {
        try { drive = new MecanumDrive(hardwareMap); }
        catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void loop() {
        if (drive == null) {
            telemetry.addData("DRIVE FAILED", error);
            telemetry.update();
            return;
        }
        String which = "none";
        if (gamepad1.a) { drive.testWheel(0, 0.3); which = "frontLeft"; }
        else if (gamepad1.b) { drive.testWheel(1, 0.3); which = "frontRight"; }
        else if (gamepad1.x) { drive.testWheel(2, 0.3); which = "backLeft"; }
        else if (gamepad1.y) { drive.testWheel(3, 0.3); which = "backRight"; }
        else drive.driveRobot(-gamepad1.left_stick_y * 0.5, -gamepad1.left_stick_x * 0.5,
                -gamepad1.right_stick_x * 0.5);
        telemetry.addLine("A=FL B=FR X=BL Y=BR. Each must roll FORWARD.");
        telemetry.addLine("Sticks = robot-centric drive at 50%.");
        telemetry.addData("Running", which);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
    }
}
