package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/** LAST-RESORT auto: no sensors at all. Drives forward on a timer. 3 pts LEAVE. */
@Autonomous(name = "Auto: Leave (Timed)", group = "Comp", preselectTeleOp = "TeleOp")
public class AutoLeaveTimed extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        AutoSteps steps = new AutoSteps(this, robot);
        while (opModeInInit()) {
            robot.addStatus(telemetry);
            telemetry.addData("Plan", "wait %.1fs, forward %.2f power for %.1fs",
                    AUTO_START_DELAY_S, AUTO_TIMED_POWER, AUTO_TIMED_SECONDS);
            telemetry.update();
        }
        if (isStopRequested()) return;
        steps.waitSeconds(AUTO_START_DELAY_S);
        steps.leaveTimed();
        robot.stop();
    }
}
