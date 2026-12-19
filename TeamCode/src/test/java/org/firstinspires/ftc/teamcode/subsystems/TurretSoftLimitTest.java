package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.*;

import org.junit.Test;

/** WeekThreeBot's +/-85 deg wire limit: no command or tracking frame may push past it. */
public class TurretSoftLimitTest {
    private static final long MS = 1_000_000L;

    @Test public void setGoalClampsToSoftLimit() {
        TurretController c = new TurretController();
        c.softLimitDeg = 85;
        c.reset(0, 0);
        c.setGoal(170, 0, 0);
        assertEquals(85, c.goal(), 1e-9);
        c.setGoal(-120, 0, 0);
        assertEquals(-85, c.goal(), 1e-9);
        c.setGoal(180, 0, 0); // dead zone side: still inside the soft limit
        assertTrue(Math.abs(c.goal()) <= 85);
    }

    @Test public void softLimitFollowsZeroOffsetFrame() {
        TurretController c = new TurretController();
        c.softLimitDeg = 85;
        c.reset(5, 0);
        c.setGoal(100, 5, 0);
        assertEquals(85, c.goal(), 1e-9); // robot-relative, not servo-relative
    }

    @Test public void trackingNeverPushesPastSoftLimit() {
        TurretController c = new TurretController();
        c.softLimitDeg = 85;
        c.reset(0, 0);
        long t = 0;
        c.setGoal(80, 0, t);
        for (int i = 0; i < 300; i++) { t += 10 * MS; c.update(t); } // past first-move hold, ramp done
        c.startTracking();
        for (int i = 0; i < 500; i++) {
            t += 10 * MS;
            c.update(t);
            // target keeps reading far to the left (counterclockwise), beyond the limit
            c.onFrame(-40, t - 30 * MS, 0);
            assertTrue("goal " + c.goal(), c.goal() <= 85 + 1e-9);
            assertTrue("angle " + c.angle(), c.angle() <= 85 + 1e-9);
        }
    }

    @Test public void defaultIsNoExtraLimit() {
        TurretController c = new TurretController();
        c.reset(0, 0);
        c.setGoal(170, 0, 0);
        assertEquals(170, c.goal(), 1e-9);
    }
}
