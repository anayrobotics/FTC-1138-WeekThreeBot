package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretMath;
import org.firstinspires.ftc.teamcode.util.Button;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Turret servo only, no camera. At START the Axon jumps to its center (first command), then 0 deg.
 *   A = 0 deg    X = +30 deg (LEFT)    B = -30 deg (RIGHT)
 *   Dpad left/right = soft limit +85 / -85     Left stick X = manual
 *   Dpad up/down = trim zero offset +1 / -1 deg (copy into TURRET_ZERO_OFFSET_DEG)
 *
 * 1. Direction: X must turn it LEFT (counterclockwise from above). Else flip TURRET_REVERSED.
 * 2. Range: X must turn it ~30 deg. Only ~15 deg = Axon is in 180 deg mode (see RobotConstants);
 *    the turret then moves half of what is commanded. Check this BEFORE pressing dpad left/right.
 * 3. Zero: A, then trim until it faces exactly forward. Copy the number into RobotConstants.
 * 4. Speed: dpad left then right. It must follow smoothly and stop when "model" stops.
 *    Lags/overshoots: lower TURRET_MAX_DEG_PER_SEC.
 */
@TeleOp(name = "Test 3: Turret", group = "Test")
public class TestTurret extends OpMode {
    private Turret turret;
    private String error;
    private final Button a = new Button(), x = new Button(), b = new Button(),
            l = new Button(), r = new Button(), up = new Button(), down = new Button();
    private final ElapsedTime dt = new ElapsedTime();

    @Override
    public void init() {
        try { turret = new Turret(hardwareMap); } catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void start() {
        if (turret != null) turret.setTargetAngle(0);
        dt.reset();
    }

    @Override
    public void loop() {
        if (turret == null) { telemetry.addData("TURRET FAILED", error); telemetry.update(); return; }
        double d = dt.seconds();
        dt.reset();
        if (a.pressed(gamepad1.a)) turret.setTargetAngle(0);
        if (x.pressed(gamepad1.x)) turret.setTargetAngle(30);
        if (b.pressed(gamepad1.b)) turret.setTargetAngle(-30);
        if (l.pressed(gamepad1.dpad_left)) turret.setTargetAngle(TURRET_SOFT_LIMIT_DEG);
        if (r.pressed(gamepad1.dpad_right)) turret.setTargetAngle(-TURRET_SOFT_LIMIT_DEG);
        if (up.pressed(gamepad1.dpad_up)) trim(1);
        if (down.pressed(gamepad1.dpad_down)) trim(-1);
        turret.manual(gamepad1.left_stick_x, d);
        turret.update();

        turret.addTelemetry(telemetry);
        telemetry.addData("Zero offset", "%.1f deg (copy into TURRET_ZERO_OFFSET_DEG)", Turret.zeroOffsetDeg);
        telemetry.addData("Servo position", "%.3f",
                TurretMath.toServoPosition(turret.getAngle() + Turret.zeroOffsetDeg));
        telemetry.addData("At goal", turret.atTarget());
        telemetry.addLine("A 0 | X +30 | B -30 | dpad L/R limits | dpad U/D trim | LS manual");
        telemetry.update();
    }

    private void trim(double deg) {
        Turret.zeroOffsetDeg += deg;
        turret.setTargetAngle(turret.getTargetAngle());
    }
}
