package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Axon MK2 turret, plain SDK (port of MainBot2027 Turret without NextFTC).
 * No feedback wire: TurretController models the angle. Angles are robot-relative degrees,
 * + = counterclockwise, 0 = turret forward. Limited to +/-TURRET_SOFT_LIMIT_DEG for the wires.
 *
 * NOTHING is sent to the servo until the first setTargetAngle(): call that at START, never in init (G403).
 */
public class Turret {
    /** Mutable so "Test 3: Turret" can trim it live. Copy the trimmed value into RobotConstants. */
    public static double zeroOffsetDeg = TURRET_ZERO_OFFSET_DEG;

    private final ServoImplEx servo;
    protected final TurretController ctl = new TurretController();

    public Turret(HardwareMap hw) {
        servo = Hw.get(hw, ServoImplEx.class, TURRET);
        servo.setPwmRange(new PwmControl.PwmRange(TURRET_PWM_LOW_US, TURRET_PWM_HIGH_US));
        servo.setDirection(TURRET_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        pushTunables();
        ctl.reset(zeroOffsetDeg, System.nanoTime());
    }

    protected void pushTunables() {
        ctl.maxDegPerSec = TURRET_MAX_DEG_PER_SEC;
        ctl.firstMoveHoldMs = TURRET_FIRST_MOVE_HOLD_MS;
        ctl.servoLagMs = TURRET_SERVO_LAG_MS;
        ctl.softLimitDeg = TURRET_SOFT_LIMIT_DEG;
    }

    /** Call once per loop (Robot.update does). Sends nothing until the first command. */
    public void update() {
        long now = System.nanoTime();
        ctl.update(now);
        if (ctl.powered()) servo.setPosition(TurretMath.toServoPosition(ctl.angle() + zeroOffsetDeg));
    }

    /** Robot-relative degrees; clamped to the soft limit. The first call powers the servo. */
    public void setTargetAngle(double deg) {
        ctl.setGoal(deg, zeroOffsetDeg, System.nanoTime());
    }

    /** Stick right = turn right. dtSec = time since last call. Centered stick sends nothing. */
    public void manual(double stick, double dtSec) {
        if (Math.abs(stick) < TURRET_STICK_DEADBAND) return;
        double step = TURRET_MANUAL_DEG_PER_SEC * dtSec;
        setTargetAngle(TurretMath.nudge(ctl.goal(), -stick * step, zeroOffsetDeg));
    }

    public double getTargetAngle() { return ctl.goal(); }
    public double getAngle() { return ctl.angle(); }
    public boolean powered() { return ctl.powered(); }
    public boolean atTarget() { return ctl.arrived(System.nanoTime(), TURRET_TOLERANCE_DEG); }
    public boolean atLimit() { return Math.abs(ctl.goal()) >= TURRET_SOFT_LIMIT_DEG - 0.01; }

    public void addTelemetry(Telemetry t) {
        long now = System.nanoTime();
        t.addData("Turret", "goal %.1f  model %.1f deg  %s%s", ctl.goal(), ctl.angle(),
                !ctl.powered() ? "unpowered" : ctl.ready(now) ? "" : "first jump...",
                atLimit() ? "  AT LIMIT: turn the robot" : "");
    }
}
