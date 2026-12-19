package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.HiveAim.aimTx;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.subsystems.HiveAim.Tag;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

public class HiveAimTest {
    private static final double EPS = 1e-9;

    @Test public void nothingInViewIsNaN() {
        assertTrue(Double.isNaN(aimTx(Collections.emptyList(), true)));
    }

    @Test public void averagesUpwardCellOfOwnAlliance() {
        assertEquals(-4, aimTx(Arrays.asList(
                new Tag(30, -6, 2), new Tag(31, -2, -3),   // red far, upright
                new Tag(34, 20, 178), new Tag(35, 22, -179), // red audience, upside down
                new Tag(42, 10, 0)), true), EPS);           // blue tag, ignored for red
    }

    @Test public void blueIgnoresRedAndDownwardTags() {
        assertEquals(5, aimTx(Arrays.asList(
                new Tag(30, -6, 0), new Tag(38, 4, 1), new Tag(39, 6, 1), new Tag(42, 30, 175)), false), EPS);
        assertTrue(Double.isNaN(aimTx(Arrays.asList(new Tag(38, 4, 170), new Tag(30, 1, 0)), false)));
    }

    @Test public void nonHiveTagsIgnored() {
        assertTrue(Double.isNaN(aimTx(Arrays.asList(new Tag(20, 1, 0), new Tag(46, 1, 0), new Tag(29, 1, 0)), true)));
    }

    @Test public void moreTagsWinsWhenBothCellsPassRoll() {
        assertEquals(10, aimTx(Arrays.asList(
                new Tag(30, -5, 0), new Tag(34, 9, 0), new Tag(35, 11, 0)), true), EPS);
    }

    @Test public void steadyHoldsTheCenterWhenTagsDropOut() {
        HiveAim.Steady a = new HiveAim.Steady();
        // red far CELL centered at 0, tags spread ±6°
        assertEquals(0, a.aimTx(Arrays.asList(new Tag(30, -6, 0), new Tag(31, -2, 0), new Tag(32, 2, 0), new Tag(33, 6, 0)), true), EPS);
        assertEquals(4, a.lastCount());
        // two tags flicker out: a plain average jumps to 4, the steady one stays at 0
        assertEquals(4, aimTx(Arrays.asList(new Tag(32, 2, 0), new Tag(33, 6, 0)), true), EPS);
        assertEquals(0, a.aimTx(Arrays.asList(new Tag(32, 2, 0), new Tag(33, 6, 0)), true), EPS);
        assertEquals(2, a.lastCount());
        // CELL moved 3° right, one tag visible: still follows
        assertEquals(3, a.aimTx(Arrays.asList(new Tag(30, -3, 0)), true), EPS);
    }

    @Test public void steadyFallsBackToAverageUntilItHasSeenAllFour() {
        HiveAim.Steady a = new HiveAim.Steady();
        assertEquals(4, a.aimTx(Arrays.asList(new Tag(32, 2, 0), new Tag(33, 6, 0)), true), EPS);
        assertTrue(Double.isNaN(a.aimTx(Collections.emptyList(), true)));
        assertEquals(0, a.lastCount());
    }

    @Test public void steadyForgetsOffsetsWhenTheUpwardCellChanges() {
        HiveAim.Steady a = new HiveAim.Steady();
        a.aimTx(Arrays.asList(new Tag(30, -6, 0), new Tag(31, -2, 0), new Tag(32, 2, 0), new Tag(33, 6, 0)), true);
        // after a TIP the audience CELL is up; IDs 34-37, nothing learned for it
        assertEquals(5, a.aimTx(Arrays.asList(new Tag(34, 4, 0), new Tag(35, 6, 0)), true), EPS);
        // and back on the far CELL, old offsets are gone too
        assertEquals(4, a.aimTx(Arrays.asList(new Tag(32, 2, 0), new Tag(33, 6, 0)), true), EPS);
    }
}
