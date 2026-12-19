package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.TurretMath.*;
import static org.junit.Assert.*;

import org.junit.Test;

public class TurretMathTest {
    private static final double EPS = 1e-9;

    @Test public void wrapKeepsAnglesInMinus180To180() {
        assertEquals(0, wrap(0), EPS);
        assertEquals(0, wrap(360), EPS);
        assertEquals(0, wrap(-720), EPS);
        assertEquals(90, wrap(450), EPS);
        assertEquals(-90, wrap(270), EPS);
        assertEquals(-180, wrap(180), EPS);
        assertEquals(-180, wrap(-180), EPS);
        assertEquals(179, wrap(-181), EPS);
    }

    @Test public void reachableAnglesPassThrough() {
        assertEquals(0, reachable(0), EPS);
        assertEquals(90, reachable(90), EPS);
        assertEquals(-175, reachable(-175), EPS);
        assertEquals(175, reachable(175), EPS);
        assertEquals(MAX_ANGLE, reachable(MAX_ANGLE), EPS);
        assertEquals(-90, reachable(270), EPS); // auto-aim may hand us unwrapped angles
    }

    @Test public void deadZoneGoesToNearestLimit() {
        assertEquals(MAX_ANGLE, reachable(178), EPS);
        assertEquals(MIN_ANGLE, reachable(-178), EPS);
        assertEquals(MIN_ANGLE, reachable(180), EPS); // 180 wraps to -180
        assertEquals(MAX_ANGLE, reachable(-182), EPS);  // -182 wraps to 178
        assertTrue(inDeadZone(180));
        assertTrue(inDeadZone(178));
        assertFalse(inDeadZone(177));
        assertFalse(inDeadZone(175));
        assertFalse(inDeadZone(-175));
    }

    @Test public void nudgeStopsAtLimitsWithoutWrapping() {
        assertEquals(100, nudge(90, 10), EPS);
        assertEquals(80, nudge(90, -10), EPS);
        // slow loop at the limit: MAX + 6 would wrap to the other side via reachable(); nudge must hold MAX
        assertEquals(MAX_ANGLE, nudge(MAX_ANGLE, 6), EPS);
        assertEquals(MIN_ANGLE, nudge(MIN_ANGLE, -6), EPS);
        assertEquals(MAX_ANGLE, nudge(170, 500), EPS);
        assertEquals(MIN_ANGLE, nudge(-170, -500), EPS);
        // the bug this replaces: wrapping a stick step flips the turret to the far limit
        assertEquals(MIN_ANGLE, reachable(175 + 6), EPS);
    }

    /** Steps an aim angle the way the right stick / auto-aim does and counts turret flips. */
    private static int flipsDuringSweep(double from, double step, int steps) {
        double aim = from, prev = reachable(aim);
        int flips = 0;
        for (int i = 0; i < steps; i++) {
            aim = wrap(aim + step);
            double t = reachable(aim);
            if (Math.abs(t - prev) > 180) flips++;
            prev = t;
        }
        return flips;
    }

    @Test public void aimSweepAcrossBehindFlipsToOtherLimitOnce() {
        assertEquals(1, flipsDuringSweep(170, 0.5, 40));   // 170 -> 190, turning left
        assertEquals(1, flipsDuringSweep(-170, -0.5, 40)); // -170 -> -190, turning right
        assertEquals(0, flipsDuringSweep(-90, 0.5, 360));  // -90 -> +90, never crosses behind
        // holds the limit while aim is in the dead zone, flips only once aim passes 180
        assertEquals(MAX_ANGLE, reachable(wrap(179.5)), EPS);
        assertEquals(MIN_ANGLE, reachable(wrap(180.5)), EPS);
        assertEquals(-170, reachable(wrap(190)), EPS);
    }

    @Test public void servoPositionCoversFullRange() {
        assertEquals(0.5, toServoPosition(0), EPS);
        assertEquals(0.0, toServoPosition(MIN_ANGLE), EPS);
        assertEquals(1.0, toServoPosition(MAX_ANGLE), EPS);
        assertEquals(0.5 + 90 / SERVO_RANGE_DEG, toServoPosition(90), EPS);
    }

    @Test public void anyRequestGivesValidServoPosition() {
        for (double deg = -1000; deg <= 1000; deg += 0.5) {
            double pos = toServoPosition(reachable(deg));
            assertTrue("deg=" + deg, pos >= 0 && pos <= 1);
        }
    }

    @Test public void slewMovesAtMostMaxStepAndStopsOnTarget() {
        assertEquals(5, slew(0, 90, 5), EPS);
        assertEquals(-5, slew(0, -90, 5), EPS);
        assertEquals(90, slew(88, 90, 5), EPS); // never overshoots
        assertEquals(90, slew(90, 90, 5), EPS);
        double a = MIN_ANGLE;
        for (int i = 0; i < 119; i++) a = slew(a, MAX_ANGLE, 3);
        assertEquals(MAX_ANGLE, a, EPS); // 355° at 3°/step arrives within 119 steps
    }

    @Test public void servoPositionClampsOutOfRange() {
        assertEquals(1.0, toServoPosition(MAX_ANGLE + 1), EPS); // live zero trim at a limit
        assertEquals(0.0, toServoPosition(MIN_ANGLE - 1), EPS);
    }

    @Test public void zeroOffsetShiftsLimitsAndWedge() {
        // forward sits 10° CCW of servo center: limits are 167.5 and -187.5, wedge is 167.5..172.5
        assertEquals(90, reachable(90, 10), EPS);
        assertEquals(167.5, reachable(168, 10), EPS);
        assertEquals(167.5, reachable(169, 10), EPS);
        assertEquals(-187.5, reachable(171, 10), EPS);  // nearer the other limit (= 172.5 the long way)
        assertEquals(-185, reachable(175, 10), EPS);    // reachable behind, the long way round
        assertEquals(-187.5, reachable(-187.5, 10), EPS);
        assertEquals(-167.5, reachable(-170, -10), EPS);
        assertEquals(187.5, reachable(187.5, -10), EPS);
        for (double z : new double[] {-10, 0, 10})
            for (double deg = -400; deg <= 400; deg += 0.5) {
                double pos = toServoPosition(reachable(deg, z) + z);
                assertTrue(pos >= 0 && pos <= 1);
            }
    }

    @Test public void nudgeWithOffsetStopsAtShiftedLimits() {
        assertEquals(167.5, nudge(165, 10, 10), EPS);
        assertEquals(-187.5, nudge(-185, -10, 10), EPS);
        assertEquals(-180, nudge(-175, -5, 10), EPS); // goes past -180 without wrapping
    }
}
