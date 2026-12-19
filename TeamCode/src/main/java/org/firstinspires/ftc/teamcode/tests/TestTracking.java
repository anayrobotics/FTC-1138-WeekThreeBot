package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Button;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Turret + Limelight tracking only (tracking half of MainBot2027 TurretTest). Run Test 3 and 4a first.
 * INIT: B = red, X = blue (default red).
 * After START:
 *   Left bumper  toggle tracking     Left stick X  manual (turns tracking off)
 *   A            turret to 0         Back          flip tracking sign (copy into TRACK_SIGN)
 *
 * Put a HIVE within ~15 deg of the middle, robot STILL, toggle tracking on: it should settle
 * "ON TARGET" in about a second. The first lock-on creeps 2 deg at a time while it checks the sign.
 * Turns AWAY ("TRACKING TURNED AWAY")? Re-check Test 3 step 1, then press Back, toggle off/on.
 * After copying the working sign into TRACK_SIGN, redeploy and recheck: the live flip is lost on restart.
 * Hunts back and forth: lower TRACK_GAIN. Jitters on target: raise TRACK_DEADBAND_DEG.
 * Overshoots after a big move: raise TURRET_SERVO_LAG_MS. Tags drop while turning: lower exposure.
 */
@TeleOp(name = "Test 4b: Turret Tracking", group = "Test")
public class TestTracking extends OpMode {
    private Turret turret;
    private HiveTracker tracker;
    private String error;
    private boolean red = true;
    private final Button lb = new Button(), a = new Button(), back = new Button();
    private final ElapsedTime dt = new ElapsedTime();

    @Override
    public void init() {
        try {
            turret = new Turret(hardwareMap);
            tracker = new HiveTracker(hardwareMap, turret);
        } catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void init_loop() {
        if (gamepad1.b) red = true;
        if (gamepad1.x) red = false;
        telemetry.addData("alliance", "%s  (B = red, X = blue)", red ? "RED" : "BLUE");
        if (error != null) telemetry.addData("FAILED", error);
        telemetry.update();
    }

    @Override
    public void start() {
        if (turret != null) turret.setTargetAngle(0); // Axon first jump happens now
        dt.reset();
    }

    @Override
    public void loop() {
        if (tracker == null) { telemetry.addData("FAILED", error); telemetry.update(); return; }
        double d = dt.seconds();
        dt.reset();
        if (lb.pressed(gamepad1.left_bumper)) { if (tracker.isTracking()) tracker.stop(); else tracker.start(); }
        if (a.pressed(gamepad1.a)) { tracker.stop(); turret.setTargetAngle(0); }
        if (back.pressed(gamepad1.back)) tracker.flipSign();
        if (Math.abs(gamepad1.left_stick_x) >= 0.05) { tracker.stop(); turret.manual(gamepad1.left_stick_x, d); }

        turret.update();
        tracker.update(red);

        telemetry.addData("alliance", red ? "RED" : "BLUE");
        telemetry.addData("track sign", "%+.0f", HiveTracker.trackSign);
        turret.addTelemetry(telemetry);
        tracker.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() { if (tracker != null) { tracker.stop(); tracker.stopVision(); } }
}
