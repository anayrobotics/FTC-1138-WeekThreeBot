package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.util.Button;

/**
 * GAMEPAD 1 (driver)
 *   Left stick      drive              Right stick X   turn
 *   Right bumper    slow mode (hold)
 *   Options         reset heading: press while robot faces AWAY from the driver station
 *   Back/Share      toggle FIELD-centric / ROBOT-centric
 * Field-centric needs Pinpoint READY; otherwise it drops to robot-centric automatically.
 */
@TeleOp(name = "TeleOp", group = "Comp")
public class TeleOpMain extends OpMode {
    protected Robot robot;
    private boolean fieldCentric = true;
    private final Button resetHeadingBtn = new Button(), modeBtn = new Button();

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        // Do NOT reset Pinpoint here: keep heading from Auto. Nothing moves in init (G403).
    }

    @Override
    public void init_loop() {
        robot.update();
        telemetry.addLine("Nothing moves until START.");
        robot.addStatus(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        robot.update();
        driveControls();
        robot.addStatus(telemetry);
        telemetry.update();
    }

    protected void driveControls() {
        if (robot.drive == null) {
            telemetry.addLine("!! DRIVE DISABLED (see Drive status)");
            return;
        }
        if (modeBtn.pressed(gamepad1.back)) fieldCentric = !fieldCentric;
        if (resetHeadingBtn.pressed(gamepad1.options) && robot.odo != null) robot.odo.resetHeading();

        double s = gamepad1.right_bumper ? DRIVE_SLOW_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * s;
        double left = -gamepad1.left_stick_x * s;
        double turn = -gamepad1.right_stick_x * s;

        boolean useField = fieldCentric && robot.odoReady();
        if (useField) robot.drive.driveField(forward, left, turn, robot.odo.headingRad());
        else robot.drive.driveRobot(forward, left, turn);

        telemetry.addData("Drive mode", useField ? "FIELD" : (fieldCentric ? "ROBOT (Pinpoint not ready!)" : "ROBOT"));
        if (robot.odo != null) telemetry.addData("Heading", "%.1f deg", robot.odo.headingDeg());
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
