package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/** Building blocks for autos. Each step is self-contained and always ends with motors stopped. */
public class AutoSteps {
    private final LinearOpMode op;
    private final Robot robot;

    public AutoSteps(LinearOpMode op, Robot robot) {
        this.op = op;
        this.robot = robot;
    }

    public void waitSeconds(double s) {
        ElapsedTime t = new ElapsedTime();
        while (op.opModeIsActive() && t.seconds() < s) {
            robot.update();
            op.telemetry.addData("Phase", "waiting %.1f", s - t.seconds());
            op.telemetry.update();
        }
    }

    /** Zero sensors: drive forward on a timer. */
    public void leaveTimed() {
        if (robot.drive == null) return;
        ElapsedTime t = new ElapsedTime();
        while (op.opModeIsActive() && t.seconds() < AUTO_TIMED_SECONDS) {
            robot.drive.driveRobot(AUTO_TIMED_POWER, 0, 0);
            op.telemetry.addData("Phase", "leave (timed)");
            op.telemetry.update();
        }
        robot.drive.stop();
    }

    /** Drive the LEAVE move with Pinpoint (P control + heading hold). Falls back to timed if Pinpoint isn't READY at the start; stops if it is lost on the way. */
    public void leavePinpoint() {
        if (robot.drive == null) return;
        robot.update();
        if (!robot.odoReady()) {
            op.telemetry.log().add("Pinpoint not ready: using timed leave");
            leaveTimed();
            return;
        }
        double sx = robot.odo.xIn(), sy = robot.odo.yIn(), sh = robot.odo.headingRad();
        double tx = sx + AUTO_LEAVE_FORWARD_IN * Math.cos(sh) - AUTO_LEAVE_LEFT_IN * Math.sin(sh);
        double ty = sy + AUTO_LEAVE_FORWARD_IN * Math.sin(sh) + AUTO_LEAVE_LEFT_IN * Math.cos(sh);

        ElapsedTime t = new ElapsedTime(), sinceReady = new ElapsedTime();
        while (op.opModeIsActive() && t.seconds() < AUTO_DRIVE_TIMEOUT_S) {
            robot.update();
            // An unplugged Pinpoint reads (0, 0), which looks like "24 in to go" forever. Never drive
            // on a reading that isn't READY; ride out a glitch, give up if it lasts.
            if (!robot.odoReady()) {
                robot.drive.stop();
                if (sinceReady.seconds() > AUTO_PINPOINT_LOST_S) {
                    op.telemetry.log().add("Pinpoint lost while leaving: stopped");
                    break;
                }
                op.telemetry.addData("Phase", "leave: Pinpoint not ready");
                op.telemetry.update();
                continue;
            }
            sinceReady.reset();
            double h = robot.odo.headingRad();
            double ex = tx - robot.odo.xIn(), ey = ty - robot.odo.yIn();
            double dist = Math.hypot(ex, ey);
            if (dist < AUTO_POS_TOLERANCE_IN) break;

            double fwdErr = ex * Math.cos(h) + ey * Math.sin(h);
            double leftErr = -ex * Math.sin(h) + ey * Math.cos(h);
            double hErrDeg = Math.toDegrees(wrap(sh - h));

            double fwd = clip(AUTO_DRIVE_KP * fwdErr, AUTO_DRIVE_MAX_POWER);
            double left = clip(AUTO_DRIVE_KP * leftErr, AUTO_DRIVE_MAX_POWER);
            double mag = Math.hypot(fwd, left);
            if (mag > 0 && mag < AUTO_DRIVE_MIN_POWER) {
                fwd *= AUTO_DRIVE_MIN_POWER / mag;
                left *= AUTO_DRIVE_MIN_POWER / mag;
            }
            robot.drive.driveRobot(fwd, left, clip(AUTO_HEADING_KP * hErrDeg, 0.3));

            op.telemetry.addData("Phase", "leave (pinpoint)");
            op.telemetry.addData("Error", "%.1f in  heading %.1f deg", dist, hErrDeg);
            op.telemetry.update();
        }
        robot.drive.stop();
    }

    /**
     * Spin up to RPM_AUTO and aim (or timeout), then feed for AUTO_FEED_TIME_S. Feeding pauses whenever the
     * flywheel drops out of tolerance, unless it never got there before the timeout (weak battery:
     * it settles just under tolerance) or its encoder looks dead: then it feeds anyway.
     * Leaves the flywheel and feeder stopped.
     */
    public void shoot() {
        if (robot.flywheel == null || robot.feeder == null) {
            op.telemetry.log().add("Shooter missing: skipping shoot");
            return;
        }
        robot.flywheel.setTargetRpm(RPM_AUTO);
        ElapsedTime t = new ElapsedTime();
        while (op.opModeIsActive() && t.seconds() < AUTO_SPINUP_TIMEOUT_S
                && !(robot.flywheel.atSpeed() && aimReady())) {
            robot.update();
            beforeShotLoop();
            op.telemetry.addData("Phase", "spin up");
            op.telemetry.addData("Flywheel", "%.0f / %.0f", robot.flywheel.getRpm(), RPM_AUTO);
            op.telemetry.update();
        }
        boolean tooSlow = !robot.flywheel.atSpeed();
        if (tooSlow) op.telemetry.log().add("Flywheel not at speed after spin-up: feeding anyway");
        t.reset();
        while (op.opModeIsActive() && t.seconds() < AUTO_FEED_TIME_S) {
            robot.update();
            beforeShotLoop();
            boolean ok = tooSlow || robot.flywheel.atSpeed() || robot.flywheel.encoderSuspect();
            if (ok) robot.feeder.feed(); else robot.feeder.intake(0);
            op.telemetry.addData("Phase", "feeding");
            op.telemetry.addData("Flywheel", "%.0f / %.0f %s", robot.flywheel.getRpm(), RPM_AUTO,
                    robot.flywheel.encoderSuspect() ? "ENCODER DEAD, feeding ungated" : "");
            op.telemetry.addData("Feeding", ok);
            op.telemetry.update();
        }
        robot.feeder.stop();
        robot.flywheel.stop();
    }

    /** Hook for later layers (turret hold/aim) that must run every loop while shooting. */
    protected void beforeShotLoop() {}

    /** Hook for tracking: false holds the first shot, up to AUTO_SPINUP_TIMEOUT_S. */
    protected boolean aimReady() { return true; }

    static double clip(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }

    static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
