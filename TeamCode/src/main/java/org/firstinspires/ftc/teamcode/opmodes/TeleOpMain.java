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
 *
 * GAMEPAD 2 (operator)
 *   Right trigger   intake            Left trigger    outtake (spit opponent NECTAR / 5th ball)
 *   A / B / Y       flywheel CLOSE / MID / FAR          X   flywheel OFF
 *   Dpad up/down    trim current RPM +/-100
 *   Right bumper    SHOOT (hold): feeds only while flywheel is within 7% of target
 *   Left bumper     FORCE SHOOT (hold): feeds no matter what. Use if the flywheel encoder died.
 * Rumbles gamepad 2 when the flywheel reaches speed.
 * Driver counts balls: max 4 POLLEN+NECTAR combined (G407).
 */
@TeleOp(name = "TeleOp", group = "Comp")
public class TeleOpMain extends OpMode {
    protected Robot robot;
    private boolean fieldCentric = true;
    private final Button resetHeadingBtn = new Button(), modeBtn = new Button();
    private final Button aBtn = new Button(), bBtn = new Button(), yBtn = new Button(), xBtn = new Button();
    private final Button upBtn = new Button(), downBtn = new Button();
    private boolean wasAtSpeed = false;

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
        shooterControls();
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

    protected void shooterControls() {
        if (robot.flywheel != null) {
            double rpm = robot.flywheel.getTargetRpm();
            if (aBtn.pressed(gamepad2.a)) rpm = RPM_CLOSE;
            if (bBtn.pressed(gamepad2.b)) rpm = RPM_MID;
            if (yBtn.pressed(gamepad2.y)) rpm = RPM_FAR;
            if (xBtn.pressed(gamepad2.x)) rpm = 0;
            if (upBtn.pressed(gamepad2.dpad_up) && rpm > 0) rpm += RPM_TRIM_STEP;
            if (downBtn.pressed(gamepad2.dpad_down) && rpm > 0) rpm = Math.max(RPM_TRIM_STEP, rpm - RPM_TRIM_STEP);
            robot.flywheel.setTargetRpm(rpm);

            boolean atSpeed = robot.flywheel.atSpeed();
            if (atSpeed && !wasAtSpeed) gamepad2.rumble(150);
            wasAtSpeed = atSpeed;
            telemetry.addData("Flywheel", "%.0f / %.0f rpm %s", robot.flywheel.getRpm(),
                    robot.flywheel.getTargetRpm(), atSpeed ? "READY" : "");
            if (robot.flywheel.encoderSuspect())
                telemetry.addLine("!! FLYWHEEL ENCODER READS 0: check cable. Use LEFT BUMPER force shoot.");
        } else {
            telemetry.addLine("!! FLYWHEEL DISABLED");
        }

        if (robot.feeder != null) {
            boolean gatedOk = gamepad2.right_bumper && robot.flywheel != null && robot.flywheel.atSpeed();
            boolean force = gamepad2.left_bumper;
            String feedState;
            if (gatedOk || force) {
                robot.feeder.feed();
                feedState = force ? "FORCE" : "FEEDING";
            } else {
                double p = 0;
                if (gamepad2.right_trigger > 0.2) p = INTAKE_POWER;
                else if (gamepad2.left_trigger > 0.2) p = OUTTAKE_POWER;
                robot.feeder.intake(p);
                feedState = gamepad2.right_bumper ? "waiting for flywheel" : (p > 0 ? "intake" : p < 0 ? "outtake" : "idle");
            }
            telemetry.addData("Feeder", feedState);
        } else {
            telemetry.addLine("!! FEEDER DISABLED");
        }
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
