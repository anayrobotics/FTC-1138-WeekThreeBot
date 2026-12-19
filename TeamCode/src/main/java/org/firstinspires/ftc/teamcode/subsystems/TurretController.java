package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Turret motion model and HIVE tracking with no hardware, so it runs in JUnit. Turret feeds it the
 * clock, camera frames and its tunables, and sends angle() to the servo.
 *
 * There is no feedback wire, so angle() is a model: every move ramps at a capped speed the servo
 * can keep up with, and a short history of that ramp says where the turret was at any recent moment.
 * Angles are robot-relative degrees, + = counterclockwise; zero = servo angle at turret forward.
 */
public final class TurretController {
    // tunables, set by Turret from its public statics
    public double maxDegPerSec = 150;
    public long firstMoveHoldMs = 700;
    public long servoLagMs = 50;
    public double gain = 0.35;        // share of each new frame in the averaged aim; lower = steadier, slower
    public double deadband = 1.5;     // start correcting once the aim is this far off...
    public double settleDeg = 0.5;    // ...then keep going until it is this close
    public double fullMoveDeg = 10;   // bigger errors move all the way at once: partial moves lose view
    public double wrapMarginDeg = 15;
    // WeekThreeBot: wires limit the turret to +/-softLimitDeg from turret forward (robot-relative).
    // Default = the servo's own limit, i.e. no extra limit (keeps MainBot behavior and tests).
    public double softLimitDeg = TurretMath.MAX_ANGLE;
    // +1 when turning the turret counterclockwise makes the target's tx grow (camera upright, servo
    // DIRECTION right). If either is flipped the loop pushes the target away instead: use -1.
    public double sign = 1;

    private double goal, angle;
    private boolean powered;
    private long lastNanos, holdUntilNanos, lastMoveNanos;
    private final AngleHistory history = new AngleHistory(256);
    // runaway check: how tx changed against how the turret moved, between frames 3°+ of travel apart
    private boolean ranAway;
    private double anchorAngle = Double.NaN, anchorTx;
    private int wrongVotes;
    // the sign is fixed by hardware, so one move that proves it right switches the check off for the
    // rest of the OpMode; moving targets would otherwise trip it falsely
    private boolean confirmed;
    private boolean holding = true; // within deadband: hold still, servo can't do tiny moves smoothly
    private double aimSmoothed = Double.NaN; // servo deg, frames averaged so tx noise can't trigger moves
    private static final double PROBE_STEP_DEG = 2;

    /** Start of an OpMode: unpowered, model at the servo's center. */
    public void reset(double zero, long now) {
        goal = angle = -zero;
        powered = false;
        lastNanos = holdUntilNanos = lastMoveNanos = now;
        history.clear();
        resetSignCheck();
    }

    /** Call after changing sign: checks it again from scratch. */
    public void resetSignCheck() {
        confirmed = false;
        startTracking();
    }

    /** True once a tracking move proved the sign right. Until then moves creep and the check runs. */
    public boolean signConfirmed() { return confirmed; }

    /** Call when tracking starts: clears a runaway so tracking can try again. */
    public void startTracking() {
        ranAway = false;
        aimSmoothed = Double.NaN;
        holding = true;
        anchorAngle = Double.NaN;
        wrongVotes = 0;
    }

    /**
     * True once tracking caught itself pushing the target away (the sign is wrong). The goal was
     * frozen where the turret was, and frames are ignored until startTracking().
     */
    public boolean ranAway() { return ranAway; }

    /**
     * Robot-relative target, any value; wrapped and clamped to the servo's limits. The first one
     * powers the servo. An Axon jumps to its center on its first command whatever it is sent, so
     * the model starts there and holds still for firstMoveHoldMs while that jump finishes.
     */
    public void setGoal(double deg, double zero, long now) {
        if (!powered) {
            powered = true;
            angle = -zero;
            holdUntilNanos = lastMoveNanos = now + firstMoveHoldMs * 1_000_000L;
            history.clear();
            history.add(now, angle);
        }
        goal = soft(TurretMath.reachable(deg, zero));
    }

    /** Clamp a robot-relative angle to the soft limit. */
    private double soft(double deg) {
        if (softLimitDeg >= TurretMath.MAX_ANGLE) return deg; // off: untouched MainBot behavior
        return Math.max(-softLimitDeg, Math.min(softLimitDeg, deg));
    }

    /** Advances the ramp to now. Call once per loop, before sending angle() to the servo. */
    public void update(long now) {
        if (powered && now >= holdUntilNanos) {
            double before = angle;
            angle = TurretMath.slew(angle, goal, maxDegPerSec * (now - lastNanos) / 1e9);
            if (angle != before) lastMoveNanos = now;
        }
        lastNanos = now;
        if (powered) history.add(now, angle);
    }

    /**
     * One new camera frame: the target's tx (deg, + = right of crosshair) and when the image was
     * taken. Works out the target's robot-relative bearing from where the turret was at that moment
     * and moves the goal gain of the way toward it. Each frame is an absolute aim, not a step, so
     * camera lag can't stack moves and a servo that turns a bit more or less than commanded still
     * converges. No lead: while the robot spins the turret trails by ~0.1 s worth of turning.
     * shortcut: a lead guessed from the camera feeds the turret's own motion back and makes it
     * hunt; lead with the robot's turn rate from odometry once the drive is merged in.
     *
     * @return true if the goal moved
     */
    public boolean onFrame(double tx, long capturedNanos, double zero) {
        long turretTime = capturedNanos - servoLagMs * 1_000_000L;
        // before the first-command jump finished, where the turret was is unknown
        if (ranAway || !powered || turretTime < holdUntilNanos) return false;
        double then = history.at(turretTime);
        if (Double.isNaN(then)) return false;

        // With the right sign, tx changes by about +1° per degree the turret turns (the target slides
        // the other way in the image); with the wrong sign, by -1° and the target drifts off-center.
        // Robot motion blurs single readings, so it takes two wrong ones before the first right one.
        if (confirmed) {
            // sign proven, check off
        } else if (Double.isNaN(anchorAngle)) {
            anchorAngle = then;
            anchorTx = tx;
        } else if (Math.abs(then - anchorAngle) >= 3) {
            double r = sign * (tx - anchorTx) / (then - anchorAngle);
            // wrong = the target also ended up farther off-center, which a jittering target rarely does
            if (r < -0.5 && Math.abs(tx) - Math.abs(anchorTx) >= 2.5) wrongVotes++;
            else if (r > 0.5) confirmed = true;
            anchorAngle = then;
            anchorTx = tx;
            if (!confirmed && wrongVotes >= 2) {
                ranAway = true;
                goal = angle; // stop where it is, before it drives further away
                return true;
            }
        }

        double bearing = then - sign * tx; // camera rides the turret: tx + = target clockwise

        // Work in servo degrees: the turret moves in a straight line between servo positions and
        // can never cut through the unreachable wedge, so aim at the target's one reachable spot.
        double aimServo = bearing + zero;
        double s = goal + zero;
        double t = soft(TurretMath.reachable(aimServo) - zero) + zero;
        if (Math.abs(t - s) > 180) {
            // that spot is a long swing away. If the target is only just past the limit this side,
            // wait at the limit instead, or noise near the wedge flips the turret back and forth.
            double limit = Math.signum(s) * TurretMath.MAX_ANGLE;
            double past = s > 0 ? mod360(aimServo - limit) : mod360(limit - aimServo);
            if (past < wrapMarginDeg) t = limit;
        }
        // average frames to steady the aim against tx noise; a big change (new target, long swing)
        // is taken at once, since averaging it would only drag the turret through empty view
        if (Double.isNaN(aimSmoothed) || Math.abs(t - aimSmoothed) > fullMoveDeg) aimSmoothed = t;
        else aimSmoothed += gain * (t - aimSmoothed);
        double error = aimSmoothed - s;
        // hysteresis: hold until the aim is deadband off, then correct until it is within settleDeg
        if (holding && Math.abs(error) <= deadband) return false;
        holding = Math.abs(error) <= settleDeg;
        if (holding) return false;
        double move = error;
        // until a move has shown the sign is right, creep in small steps: a wrong sign then shows up
        // within a few degrees, before it pushes the target out of view
        if (!confirmed) move = Math.max(-PROBE_STEP_DEG, Math.min(PROBE_STEP_DEG, move));
        goal = s + move - zero;
        return true;
    }

    private static double mod360(double deg) { return ((deg % 360) + 360) % 360; }

    public boolean powered() { return powered; }

    /** False while unpowered or waiting out the first-command jump. */
    public boolean ready(long now) { return powered && now >= holdUntilNanos; }

    /** The model reached the goal and has been still long enough for the real servo to catch up. */
    public boolean arrived(long now, double toleranceDeg) {
        return ready(now) && Math.abs(angle - goal) <= toleranceDeg
                && now - lastMoveNanos >= servoLagMs * 1_000_000L;
    }

    public double goal() { return goal; }

    /** Modeled turret angle, the one to send to the servo. */
    public double angle() { return angle; }
}
