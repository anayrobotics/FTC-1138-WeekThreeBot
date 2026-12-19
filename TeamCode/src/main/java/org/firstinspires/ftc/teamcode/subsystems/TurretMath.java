package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Pure turret angle math, no SDK types so it runs in plain JUnit.
 *
 * Convention: turret angle is degrees relative to robot forward, positive = counterclockwise,
 * 0 = facing forward = servo position 0.5. One Axon MK2 travels 355° (500-2500µs) driving the turret
 * 1:1, so the turret reaches -177.5..+177.5 and the 5° wedge straight behind the robot is unreachable.
 */
public final class TurretMath {
    public static final double SERVO_RANGE_DEG = 355.0;
    public static final double MAX_ANGLE = SERVO_RANGE_DEG / 2.0;
    public static final double MIN_ANGLE = -MAX_ANGLE;

    private TurretMath() {}

    /** Wraps any angle into [-180, 180). */
    public static double wrap(double deg) {
        return ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    /**
     * Turns any requested angle (unwrapped, e.g. from auto-aim: fieldAngleToGoal - robotHeading)
     * into a reachable turret angle. Targets in the dead wedge go to the nearest hard limit.
     */
    public static double reachable(double deg) {
        double a = wrap(deg);
        return Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, a));
    }

    /**
     * Moves a reachable angle by delta, stopping at the limits. Never wraps, so a big step
     * (slow loop, fast stick) can't jump the turret through the dead zone to the other limit.
     */
    public static double nudge(double fromDeg, double deltaDeg) {
        return Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, fromDeg + deltaDeg));
    }

    /** True when the requested angle falls in the unreachable wedge behind the robot. */
    public static boolean inDeadZone(double deg) {
        return Math.abs(wrap(deg)) > MAX_ANGLE;
    }

    /** Servo angle (deg from servo center) -> servo position, clamped to [0, 1]. */
    public static double toServoPosition(double servoDeg) {
        return Math.max(0, Math.min(1, 0.5 + servoDeg / SERVO_RANGE_DEG));
    }

    /**
     * reachable() for a turret whose forward sits at servo angle zero: limits are the servo's, so
     * wrap and clamp in servo degrees. Result is robot-relative and can fall outside ±180.
     */
    public static double reachable(double deg, double zero) {
        return reachable(deg + zero) - zero;
    }

    /** nudge() for a turret whose forward sits at servo angle zero: stops at the servo's real limits. */
    public static double nudge(double fromDeg, double deltaDeg, double zero) {
        return nudge(fromDeg + zero, deltaDeg) - zero;
    }

    /** Moves from toward to by at most maxStep. Models a servo that turns at a fixed speed. */
    public static double slew(double from, double to, double maxStep) {
        return from + Math.max(-maxStep, Math.min(maxStep, to - from));
    }
}
