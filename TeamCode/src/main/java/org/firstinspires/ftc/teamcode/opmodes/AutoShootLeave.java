package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Shoot preloads straight ahead, then LEAVE with Pinpoint (timed fallback).
 * Line the robot up so the shooter points at the HIVE. No vision.
 */
@Autonomous(name = "Auto: Shoot + Leave", group = "Comp", preselectTeleOp = "TeleOp")
public class AutoShootLeave extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        if (robot.odo != null) robot.odo.resetAll(); // robot must be still
        AutoSteps steps = makeSteps(robot);
        while (opModeInInit()) {
            robot.update();
            robot.addStatus(telemetry);
            telemetry.addData("Plan", "wait %.1fs, shoot at %.0f rpm for %.1fs, leave %.0f in",
                    AUTO_START_DELAY_S, RPM_AUTO, AUTO_FEED_TIME_S, AUTO_LEAVE_FORWARD_IN);
            telemetry.update();
        }
        if (isStopRequested()) return;
        onStart(robot);
        steps.waitSeconds(AUTO_START_DELAY_S);
        steps.shoot();
        afterShoot(robot);
        steps.leavePinpoint();
        robot.stop();
    }

    protected AutoSteps makeSteps(Robot robot) { return new AutoSteps(this, robot); }

    /** Between shooting and leaving. */
    protected void afterShoot(Robot robot) {}

    /** First thing after START: power the turret (Axon jumps to center, then holds forward). */
    protected void onStart(Robot robot) {
        if (robot.turret != null) robot.turret.setTargetAngle(0);
    }
}
