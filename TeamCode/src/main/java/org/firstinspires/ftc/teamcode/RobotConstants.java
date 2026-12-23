package org.firstinspires.ftc.teamcode;

/**
 * Every number you might change at the competition lives here, grouped by layer.
 * Hardware config names must match the Control Hub configuration EXACTLY (case-sensitive).
 * Change ONE thing at a time, redeploy, test, write down what you changed.
 */
public final class RobotConstants {
    private RobotConstants() {}

    // =====================================================================
    // LAYER 1: DRIVE + PINPOINT
    // =====================================================================
    public static final String FRONT_LEFT = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT = "backLeft";
    public static final String BACK_RIGHT = "backRight";
    public static final String PINPOINT = "pinpoint";

    // Run "Test: Drive Motors". Each wheel must roll the robot FORWARD. Flip the ones that don't.
    public static final boolean FRONT_LEFT_REVERSED = true;
    public static final boolean BACK_LEFT_REVERSED = true;
    public static final boolean FRONT_RIGHT_REVERSED = false;
    public static final boolean BACK_RIGHT_REVERSED = false;

    public static final double DRIVE_SLOW_SCALE = 0.4;
    public static final double STRAFE_CORRECTION = 1.1; // mecanum strafes weaker than it drives

    // Pinpoint. Offsets are PLACEHOLDERS; heading (field-centric) does not need them.
    public static final double PINPOINT_X_OFFSET_MM = 0.0;
    public static final double PINPOINT_Y_OFFSET_MM = 0.0;
    // Run "Test: Pinpoint". Push forward -> X UP. Push left -> Y UP. Flip if not.
    public static final boolean PINPOINT_X_REVERSED = false;
    public static final boolean PINPOINT_Y_REVERSED = false;

    // Auto LEAVE (robot-relative inches: + forward, + left)
    public static final double AUTO_LEAVE_FORWARD_IN = 24.0;
    public static final double AUTO_LEAVE_LEFT_IN = 0.0;
    public static final double AUTO_DRIVE_MAX_POWER = 0.45;
    public static final double AUTO_DRIVE_MIN_POWER = 0.12;
    public static final double AUTO_DRIVE_KP = 0.05;    // power per inch of error
    public static final double AUTO_HEADING_KP = 0.02;  // power per degree of error
    public static final double AUTO_POS_TOLERANCE_IN = 1.5;
    public static final double AUTO_DRIVE_TIMEOUT_S = 4.0;
    // Pinpoint not READY for this long during the LEAVE move = lost: stop instead of driving blind.
    public static final double AUTO_PINPOINT_LOST_S = 0.25;
    // "Auto: Leave (Timed)" and the Pinpoint fallback: forward at this power for this long.
    public static final double AUTO_TIMED_POWER = 0.4;
    public static final double AUTO_TIMED_SECONDS = 1.2;
    // Wait this long after START before moving (let partner go first). 0 = no wait.
    public static final double AUTO_START_DELAY_S = 0.0;
}
