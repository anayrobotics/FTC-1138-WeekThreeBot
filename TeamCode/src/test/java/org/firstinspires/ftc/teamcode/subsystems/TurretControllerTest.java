package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.*;

import org.junit.Test;

import java.util.ArrayDeque;
import java.util.Random;

public class TurretControllerTest {
    private static final long MS = 1_000_000L;

    @Test public void historyInterpolatesAndClampsToEnds() {
        AngleHistory h = new AngleHistory(4);
        assertTrue(Double.isNaN(h.at(0)));
        h.add(100, 0);
        h.add(200, 10);
        h.add(300, 30);
        assertEquals(5, h.at(150), 1e-9);
        assertEquals(20, h.at(250), 1e-9);
        assertEquals(30, h.at(999), 1e-9); // after newest
        assertEquals(0, h.at(0), 1e-9);    // before oldest
        h.add(400, 40);
        h.add(500, 50); // overwrites t=100
        assertEquals(10, h.at(0), 1e-9);
        assertEquals(45, h.at(450), 1e-9);
    }

    /**
     * Turret + camera simulator. The servo turns `scale` × what it is told, trails its command, is
     * speed-limited, and jumps to its own center on its first command. The camera sees the target
     * every 20 ms, delivers 40 ms late, sees ±27°, and loses the tags while the turret turns fast.
     */
    private static final class Sim {
        final TurretController ctl = new TurretController();
        final double zero, scale, trueZero;
        double servoDeg;          // physical servo angle, deg from servo center
        boolean jumped = false;
        long now = 0;
        double maxOvershoot = 0;
        final ArrayDeque<double[]> inFlight = new ArrayDeque<>(); // {deliverAt, capturedAt, tx}
        final Random rnd = new Random(1);
        double lastServoDeg;
        double noise = 0.1, travel = 0;
        double camSign = 1, dir = 1; // -1: camera mounted the other way up / servo DIRECTION wrong
        double servoDeadband = 0, accepted = 0; // servo ignores command changes smaller than this

        Sim(double startTurretDeg, double zero, double trueZero, double scale) {
            this.zero = zero;
            this.trueZero = trueZero;
            this.scale = scale;
            servoDeg = startTurretDeg + trueZero;
            lastServoDeg = servoDeg;
            ctl.reset(zero, now);
        }

        Sim noise(double n) { noise = n; return this; }
        Sim deadband(double d) { servoDeadband = d; return this; }
        Sim flipped(double cam, double servoDir, double trackSign) {
            camSign = cam; dir = servoDir; ctl.sign = trackSign; return this;
        }

        /** The driver roughly aims with the stick so the target is in view, then tracking takes over. */
        Sim aim(double deg) { run(800, t -> Double.NaN); ctl.setGoal(deg, zero, now); run(3000, t -> Double.NaN); return this; }

        double turret() { return servoDeg - trueZero; }

        /** Runs for ms milliseconds while the target sits at bearing(t). */
        void run(long ms, java.util.function.LongToDoubleFunction bearing) {
            for (long end = now + ms * MS; now < end; now += 10 * MS) {
                if (!ctl.powered()) ctl.setGoal(ctl.angle(), zero, now); // what trackHive does
                ctl.update(now);
                // servo: first command sends it to its center; after that it chases scale × command
                double cmd = jumped ? dir * scale * (ctl.angle() + zero) : 0;
                if (Math.abs(cmd - accepted) > servoDeadband) accepted = cmd;
                cmd = accepted;
                double step = Math.max(-6, Math.min(6, (cmd - servoDeg) * 0.25)); // ≤600°/s, ~40 ms lag
                lastServoDeg = servoDeg;
                servoDeg += step;
                travel += Math.abs(step);
                if (!jumped && Math.abs(servoDeg) < 0.5) jumped = true;
                double speed = Math.abs(servoDeg - lastServoDeg) / 0.010;
                // camera frame every 20 ms; blurred (lost) above 120°/s
                double tx = camSign * TurretMath.wrap(turret() - bearing.applyAsDouble(now)) + rnd.nextGaussian() * noise;
                if ((now / MS) % 20 == 0 && speed < 120 && Math.abs(tx) < 27)
                    inFlight.add(new double[] {now + 40 * MS, now, tx});
                while (!inFlight.isEmpty() && inFlight.peek()[0] <= now) {
                    double[] f = inFlight.poll();
                    ctl.onFrame(f[2], (long) f[1], zero);
                }
            }
        }

        /** Runs and records how far the turret goes past a fixed target it approaches from start. */
        void runTo(long ms, double target) {
            double start = turret();
            for (long end = now + ms * MS; now < end; ) {
                run(10, t -> target);
                double past = (turret() - target) * Math.signum(target - start);
                maxOvershoot = Math.max(maxOvershoot, past);
            }
        }
    }

    @Test public void locksOnWithoutOvershootDespiteLagAndScaleError() {
        for (double target : new double[] {60, -45, 3, 150, -160}) {
            for (double scale : new double[] {0.95, 1.0, 1.05}) {
                Sim s = new Sim(0, 0, 0, scale).aim(target - 15);
                s.maxOvershoot = 0;
                s.runTo(3000, target);
                String what = "target " + target + " scale " + scale;
                assertEquals(what, target, s.turret(), 1.6); // holds within the 1.5° deadband: no jitter
                assertTrue(what + " overshoot " + s.maxOvershoot, s.maxOvershoot < 2.0);
                assertFalse(what + " false runaway", s.ctl.ranAway());
            }
        }
    }

    @Test public void followsATargetSweepingPastWhileRobotTurns() {
        Sim s = new Sim(0, 0, 0, 1.0);
        s.run(800, t -> 20);
        s.run(2000, t -> 20);
        // robot spins at 60°/s, so the HIVE sweeps across at -60°/s. With no lead the turret trails
        // by ~0.1 s of turning while it spins, and closes the gap once the robot stops.
        long t0 = s.now;
        s.run(1500, t -> 20 - 60.0 * (t - t0) / 1e9);
        double expected = 20 - 60.0 * (s.now - t0) / 1e9;
        assertEquals(expected, s.turret(), 10.0);
        s.run(1000, t -> expected);
        assertEquals(expected, s.turret(), 1.0);
        assertFalse("false runaway while the robot spins", s.ctl.ranAway());
    }

    @Test public void startsWhereTheAxonJumpsNotWhereItWasLeft() {
        // turret left at +90 and the servo center is 10° off forward: first command jumps to center
        Sim s = new Sim(90, 10, 10, 1.0);
        s.run(800, t -> 5);
        assertEquals("model matches the turret after the first jump", s.turret(), s.ctl.angle(), 1.5);
        s.run(3000, t -> 5); // center is -10 here, so a target at +5 is in view
        assertEquals(5, s.turret(), 1.0);
    }

    @Test public void ignoresFramesFromBeforeTheFirstJumpEnded() {
        TurretController c = new TurretController();
        c.reset(0, 0);
        c.setGoal(0, 0, 0);
        for (long t = 0; t <= 700 * MS; t += 10 * MS) c.update(t);
        assertFalse(c.onFrame(30, 600 * MS, 0)); // captured mid-jump
        assertEquals(0, c.goal(), 1e-9);
        assertTrue(c.onFrame(10, 760 * MS, 0));
        assertEquals(-2, c.goal(), 1e-9); // half way with gain 0.5 is -5, capped to 2° until the sign is confirmed
    }

    @Test public void deadbandIgnoresTinyChanges() {
        TurretController c = new TurretController();
        c.firstMoveHoldMs = 0;
        c.reset(0, 0);
        c.setGoal(10, 0, 0);
        for (long t = 0; t <= 1000 * MS; t += 10 * MS) c.update(t);
        assertFalse(c.onFrame(0.3, 900 * MS, 0));
        assertEquals(10, c.goal(), 1e-9);
    }

    @Test public void noNaNWhenAFrameBeatsTheFirstUpdate() {
        TurretController c = new TurretController();
        c.firstMoveHoldMs = 0;
        c.reset(0, 0);
        c.setGoal(0, 0, 100 * MS);
        c.onFrame(5, 120 * MS, 0);
        assertFalse(Double.isNaN(c.goal()));
    }

    @Test public void arrivedWaitsForTheServoToCatchUp() {
        TurretController c = new TurretController();
        c.firstMoveHoldMs = 0;
        c.reset(0, 0);
        c.setGoal(3, 0, 0);
        c.update(10 * MS);   // ramp reaches 1.5
        c.update(20 * MS);   // ramp reaches 3, at goal
        assertFalse("ramp just finished, servo still lagging", c.arrived(30 * MS, 0.5));
        c.update(80 * MS);
        assertTrue(c.arrived(80 * MS, 0.5));
    }

    @Test public void targetParkedBehindDoesNotFlipFlop() {
        for (double bearing : new double[] {178, 180, 182}) {
            Sim s = new Sim(150, 0, 0, 1.0).noise(1.0).aim(165);
            s.run(4000, t -> bearing); // goes to the +177.5 limit
            s.travel = 0;
            s.run(6000, t -> bearing);
            assertTrue("bearing " + bearing + " travel " + s.travel, s.travel < 20);
            assertEquals(TurretMath.MAX_ANGLE, s.turret(), 1.5);
            assertFalse(s.ctl.ranAway());
        }
    }

    @Test public void swingsTheLongWayOnceTheTargetIsClearlyPast() {
        Sim s = new Sim(150, 0, 0, 1.0).aim(165);
        s.run(4000, t -> 175);
        s.run(6000, t -> 200); // = -160, 22.5° past the +177.5 limit
        assertEquals(-160, s.turret(), 1.0);
    }

    /** Camera the other way up, or servo DIRECTION wrong: tracking pushes the HIVE away. */
    @Test public void wrongSignIsCaughtQuicklyAndStops() {
        for (double[] f : new double[][] {{-1, 1}, {1, -1}}) {
            for (double target : new double[] {5, 15, -15}) { // HIVE within ~15° of center when tracking starts
                Sim s = new Sim(0, 0, 0, 1.0).flipped(f[0], f[1], 1);
                s.run(800, t -> Double.NaN);
                double start = s.turret();
                s.run(3000, t -> target);
                String what = "cam " + f[0] + " dir " + f[1] + " target " + target;
                assertTrue(what + " not caught", s.ctl.ranAway());
                // caught before the HIVE left view, so it never ran all the way out
                assertTrue(what + " ran " + Math.abs(s.turret() - start), Math.abs(s.turret() - start) < 20);
                double stopped = s.turret();
                s.run(2000, t -> target);
                assertEquals(what + " kept moving", stopped, s.turret(), 0.5);
            }
        }
    }

    @Test public void flippingTheSignMakesItTrack() {
        for (double[] f : new double[][] {{-1, 1}, {1, -1}}) {
            Sim s = new Sim(0, 0, 0, 1.0).flipped(f[0], f[1], -1);
            s.run(800, t -> Double.NaN);
            s.run(3000, t -> 15.0 * f[1]); // a reversed servo puts the physical target on the other side
            assertFalse(s.ctl.ranAway());
            assertEquals(15.0 * f[1], s.turret(), 1.0);
        }
    }

    @Test public void noFalseRunawayWithLagScaleAndNoise() {
        for (double scale : new double[] {0.9, 1.1})
            for (double target : new double[] {-20, 20}) {
                Sim s = new Sim(0, 0, 0, scale).noise(0.5);
                s.run(800, t -> Double.NaN);
                s.run(4000, t -> target);
                assertFalse("scale " + scale + " target " + target, s.ctl.ranAway());
            }
    }

    /** Moving targets after lock-on must never trip the check: the robot drives and bounces. */
    @Test public void noFalseRunawayOnMovingTargets() {
        for (double[] w : new double[][] {{10, 1}, {20, 1}, {40, 0.5}, {3, 3}, {8, 2}}) {
            Sim s = new Sim(0, 0, 0, 1.0).noise(0.5);
            s.run(800, t -> Double.NaN);
            s.run(60_000, t -> w[0] * Math.sin(w[1] * t / 1e9));
            assertFalse("amp " + w[0] + " rad/s " + w[1], s.ctl.ranAway());
            assertTrue(s.ctl.signConfirmed());
        }
    }

    /** Axon-like deadband plus camera noise: once on target it must hold, not lurch back and forth. */
    @Test public void holdsSteadyOnTargetWithServoDeadbandAndNoise() {
        for (double db : new double[] {0.5, 1.5})
            for (double n : new double[] {0.5, 1.0}) {
                Sim s = new Sim(0, 0, 0, 1.0).noise(n).deadband(db);
                s.run(800, t -> Double.NaN);
                s.run(4000, t -> 12);
                double lo = 999, hi = -999;
                for (int i = 0; i < 400; i++) { // 4 s on target
                    s.run(10, t -> 12);
                    lo = Math.min(lo, s.turret());
                    hi = Math.max(hi, s.turret());
                }
                String what = "servo deadband " + db + " noise " + n;
                // can't hold tighter than the servo's own slop
                assertTrue(what + " wobble " + (hi - lo), hi - lo < db + 1.0);
                assertEquals(what, 12, (hi + lo) / 2, 1.8);
            }
    }
}
