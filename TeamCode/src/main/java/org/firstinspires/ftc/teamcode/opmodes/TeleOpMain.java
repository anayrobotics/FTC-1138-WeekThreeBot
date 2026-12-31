package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.util.Button;

import com.qualcomm.robotcore.util.ElapsedTime;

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
 *   Right stick X   turret manual (stick right = turret right), stops at +/-85 deg
 *   Options         turret to forward (0 deg)
 *   Back/Share      toggle HIVE tracking (TeleOp Red/Blue only). Moving the stick turns it off.
 *                   Aim roughly at the HIVE first: it must be within ~25 deg of where the turret points.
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
    private final Button turretCenterBtn = new Button(), trackBtn = new Button();

    /** null = no alliance chosen: tracking unavailable (plain "TeleOp"). */
    protected Boolean red() { return null; }
    protected final ElapsedTime loopTimer = new ElapsedTime();

    protected boolean slowDrive() { return gamepad1.right_bumper; }
    protected Gamepad shooterPad() { return gamepad2; }
    protected double turretStick() { return gamepad2.right_stick_x; }
    protected boolean centerTurret() { return gamepad2.options; }
    protected boolean toggleTracking() { return gamepad2.back; }

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        if (robot.flywheel != null) robot.flywheel.stop();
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
    public void start() {
        if (robot.flywheel != null) robot.flywheel.stop();
        syncFlywheelPresets(shooterPad());
        // First turret command = Axon jumps to its center now, at START (never in init: G403).
        if (robot.turret != null) robot.turret.setTargetAngle(0);
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        robot.update();
        driveControls();
        shooterControls();
        turretControls(dt);
        telemetry.addData("Loop", "%.0f ms", dt * 1000);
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

        double s = slowDrive() ? DRIVE_SLOW_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * s;
        double left = -gamepad1.left_stick_x * s;
        double turn = -gamepad1.right_stick_x * s;

        boolean useField = fieldCentric && robot.odoReady();
        if (useField) robot.drive.driveField(forward, left, turn, robot.odo.headingRad());
        else robot.drive.driveRobot(forward, left, turn);

        telemetry.addData("Drive mode", useField ? "FIELD" : (fieldCentric ? "ROBOT (Pinpoint not ready!)" : "ROBOT"));
        if (robot.odo != null) telemetry.addData("Heading", "%.1f deg", robot.odo.headingDeg());
    }

    // Record already-held buttons without treating them as new presses.
    void syncFlywheelPresets(Gamepad pad) {
        aBtn.pressed(pad.a);
        bBtn.pressed(pad.b);
        yBtn.pressed(pad.y);
    }

    double flywheelTargetRpm(Gamepad pad, double rpm) {
        if (pad.start) syncFlywheelPresets(pad); // Ignore gamepad assignment (Start+A/B).
        if (aBtn.pressed(pad.a)) rpm = RPM_CLOSE;
        if (bBtn.pressed(pad.b)) rpm = RPM_MID;
        if (yBtn.pressed(pad.y)) rpm = RPM_FAR;
        if (xBtn.pressed(pad.x)) rpm = 0;
        if (upBtn.pressed(pad.dpad_up) && rpm > 0) rpm += RPM_TRIM_STEP;
        if (downBtn.pressed(pad.dpad_down) && rpm > 0) rpm = Math.max(RPM_TRIM_STEP, rpm - RPM_TRIM_STEP);
        return rpm;
    }

    protected void shooterControls() {
        Gamepad pad = shooterPad();
        if (robot.flywheel != null) {
            robot.flywheel.setTargetRpm(flywheelTargetRpm(pad, robot.flywheel.getTargetRpm()));

            boolean atSpeed = robot.flywheel.atSpeed();
            if (atSpeed && !wasAtSpeed) pad.rumble(150);
            wasAtSpeed = atSpeed;
            telemetry.addData("Flywheel", "%.0f / %.0f rpm %s", robot.flywheel.getRpm(),
                    robot.flywheel.getTargetRpm(), atSpeed ? "READY" : "");
            if (robot.flywheel.encoderSuspect())
                telemetry.addLine("!! FLYWHEEL ENCODER READS 0: check cable. Use LEFT BUMPER force shoot.");
        } else {
            telemetry.addLine("!! FLYWHEEL DISABLED");
        }

        if (robot.feeder != null) {
            boolean gatedOk = pad.right_bumper && robot.flywheel != null && robot.flywheel.atSpeed();
            boolean force = pad.left_bumper;
            String feedState;
            if (gatedOk || force) {
                robot.feeder.feed();
                feedState = force ? "FORCE" : "FEEDING";
            } else {
                double p = 0;
                if (pad.right_trigger > 0.2) p = INTAKE_POWER;
                else if (pad.left_trigger > 0.2) p = OUTTAKE_POWER;
                robot.feeder.intake(p);
                feedState = pad.right_bumper ? "waiting for flywheel" : (p > 0 ? "intake" : p < 0 ? "outtake" : "idle");
            }
            telemetry.addData("Feeder", feedState);
        } else {
            telemetry.addLine("!! FEEDER DISABLED");
        }
    }

    protected void turretControls(double dt) {
        if (robot.turret == null) {
            telemetry.addLine("!! TURRET DISABLED");
            return;
        }
        HiveTracker tr = red() == null ? null : robot.tracker;
        double stick = turretStick();
        boolean stickMoved = Math.abs(stick) >= TURRET_STICK_DEADBAND;
        if (tr != null) {
            if (trackBtn.pressed(toggleTracking())) { if (tr.isTracking()) tr.stop(); else tr.start(); }
            if (stickMoved && tr.isTracking()) tr.stop(); // driver takes over
        }
        if (turretCenterBtn.pressed(centerTurret())) {
            if (tr != null) tr.stop();
            robot.turret.setTargetAngle(0);
        }
        if (tr == null || !tr.isTracking()) robot.turret.manual(stick, dt);
        else tr.update(red());
        robot.turret.addTelemetry(telemetry);
        if (tr != null) tr.addTelemetry(telemetry);
        else if (red() != null) telemetry.addLine("!! TRACKING UNAVAILABLE (see Limelight status)");
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
