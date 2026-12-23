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

    // =====================================================================
    // LAYER 2: FLYWHEEL + INTAKE/INDEXER + TRANSFER
    // =====================================================================
    public static final String FLYWHEEL = "flywheel";
    public static final String INTAKE = "intake";      // intake + indexer, one motor
    public static final String TRANSFER = "transfer";  // indexer -> flywheel

    // Run "Test 2a: Flywheel" / "Test 2b: Intake + Transfer" and flip what spins backwards.
    public static final boolean FLYWHEEL_REVERSED = false;
    public static final boolean INTAKE_REVERSED = false;
    public static final boolean TRANSFER_REVERSED = false;

    // goBILDA Yellow Jacket 1:1 (6000 rpm), 28 encoder ticks per motor rev.
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double FLYWHEEL_MAX_RPM = 6000.0;
    // Hub velocity PIDF. F = 32767 / (max ticks per second). Slow to recover between shots: raise P.
    // Oscillates (rpm swings up and down at a steady target): lower P.
    public static final double FLYWHEEL_P = 3.0;
    public static final double FLYWHEEL_I = 0.0;
    public static final double FLYWHEEL_D = 0.0;
    public static final double FLYWHEEL_F = 32767.0 / (FLYWHEEL_MAX_RPM * FLYWHEEL_TICKS_PER_REV / 60.0);

    // Shot presets. TUNE ON THE FIELD with "Test 2a: Flywheel" (dpad trims live; copy the number here).
    public static final double RPM_CLOSE = 3000.0;
    public static final double RPM_MID = 3600.0;
    public static final double RPM_FAR = 4200.0;
    public static final double RPM_AUTO = RPM_MID;
    public static final double RPM_TRIM_STEP = 100.0;
    // Gated shooting feeds only while |rpm - target| <= target * FEED_TOLERANCE.
    public static final double FEED_TOLERANCE = 0.07;
    // Flywheel commanded for this long but reads under ENCODER_DEAD_RPM -> encoder is unplugged.
    public static final double ENCODER_CHECK_S = 1.5;
    public static final double ENCODER_DEAD_RPM = 100.0;

    public static final double INTAKE_POWER = 1.0;
    public static final double OUTTAKE_POWER = -1.0;     // spit out opponent NECTAR / a 5th ball
    public static final double INDEX_FEED_POWER = 0.8;   // intake/indexer while shooting
    public static final double TRANSFER_FEED_POWER = 1.0;

    // Auto shooting
    public static final double AUTO_SPINUP_TIMEOUT_S = 3.0; // feed anyway after this
    public static final double AUTO_FEED_TIME_S = 4.5;      // long enough to empty the preloads

    // =====================================================================
    // LAYER 3: TURRET (Axon MK2 positional, 1:1, no feedback wire). Logic from MainBot2027 turret-limelight.
    // =====================================================================
    public static final String TURRET = "turret";
    // Axon MK2 travels 355 deg over 500-2500us (TurretMath.SERVO_RANGE_DEG). If "Test 3: Turret"
    // X (+30) turns only ~15 deg, the servo is in 180 deg mode: reprogram it to 355, or set
    // TurretMath.SERVO_RANGE_DEG = 180 (unit tests assuming 355 will then fail).
    public static final int TURRET_PWM_LOW_US = 500;
    public static final int TURRET_PWM_HIGH_US = 2500;
    // Flip if +angle turns the turret CLOCKWISE seen from above (+ must be counterclockwise / left).
    public static final boolean TURRET_REVERSED = false;
    // Servo angle (deg from servo center) where the turret faces forward. Trim with dpad in Test 3.
    public static final double TURRET_ZERO_OFFSET_DEG = 0;
    // Wires: never command past this from turret-forward, either side.
    public static final double TURRET_SOFT_LIMIT_DEG = 85;
    // Ramp speed. Turret lags/overshoots a long swing: lower it.
    public static final double TURRET_MAX_DEG_PER_SEC = 150;
    // The Axon jumps to its center on its first command; the model waits this long for that.
    public static final long TURRET_FIRST_MOVE_HOLD_MS = 700;
    public static final long TURRET_SERVO_LAG_MS = 50;
    public static final double TURRET_TOLERANCE_DEG = 2;
    public static final double TURRET_MANUAL_DEG_PER_SEC = 90;
    public static final double TURRET_STICK_DEADBAND = 0.05;

    // =====================================================================
    // LAYER 4: LIMELIGHT HIVE TRACKING (MainBot2027 turret-limelight logic)
    // =====================================================================
    public static final String LIMELIGHT = "limelight";
    // Pipeline: AprilTag 36h11, camera tilted UP (HIVE tags face down). Keep exposure LOW:
    // tags blur and drop out while the turret turns. Shots land left/right: move the crosshair
    // in the Limelight web UI, not code.
    public static final int LIMELIGHT_PIPELINE = 0;
    // Share of each frame's correction applied. Hunts back and forth: lower. Slow to follow: raise (max 1).
    public static final double TRACK_GAIN = 0.35;
    // Holds still while aim is within this. Jittery on target: raise.
    public static final double TRACK_DEADBAND_DEG = 1.5;
    // +1 / -1. Tracking turns AWAY from the HIVE (telemetry says so and stops): flip it
    // (Back in Test 4b), after checking TURRET_REVERSED first.
    public static final double TRACK_SIGN = -1;
    public static final double TRACK_WRAP_MARGIN_DEG = 15;
    // No new frame for this long = target lost (frozen/unplugged Limelight looks like this too).
    public static final long TRACK_MAX_FRAME_AGE_MS = 100;
}
