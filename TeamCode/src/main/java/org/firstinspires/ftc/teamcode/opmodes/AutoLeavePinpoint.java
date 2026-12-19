package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/** LEAVE using Pinpoint for distance + heading hold. Falls back to timed if Pinpoint isn't READY. */
@Autonomous(name = "Auto: Leave (Pinpoint)", group = "Comp", preselectTeleOp = "TeleOp")
public class AutoLeavePinpoint extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        if (robot.odo != null) robot.odo.resetAll(); // robot must be still
        AutoSteps steps = new AutoSteps(this, robot);
        while (opModeInInit()) {
            robot.update();
            robot.addStatus(telemetry);
            telemetry.addData("Plan", "wait %.1fs, move %.0f in fwd / %.0f in left",
                    AUTO_START_DELAY_S, AUTO_LEAVE_FORWARD_IN, AUTO_LEAVE_LEFT_IN);
            telemetry.addData("Will use", robot.odoReady() ? "PINPOINT" : "TIMED FALLBACK");
            telemetry.update();
        }
        if (isStopRequested()) return;
        steps.waitSeconds(AUTO_START_DELAY_S);
        steps.leavePinpoint();
        robot.stop();
    }
}
