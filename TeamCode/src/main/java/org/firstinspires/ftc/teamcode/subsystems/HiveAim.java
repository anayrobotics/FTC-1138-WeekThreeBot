package org.firstinspires.ftc.teamcode.subsystems;

import java.util.List;

/**
 * Picks the alliance's scorable (upward) HIVE CELL from Limelight AprilTags. No SDK types, runs in JUnit.
 *
 * BIOBUZZ: each CELL has a 4-tag cluster on its underside. IDs 30-33 red far, 34-37 red audience,
 * 38-41 blue audience, 42-45 blue far. Only the upward CELL's tags read right-side up (|roll| < 90°);
 * the downward CELL's read near ±180°. The CELLS move every TIP, so this is for relative aim only.
 */
public final class HiveAim {
    /** One Limelight fiducial: id, tx (deg, + = right of crosshair), roll (deg, about the camera axis). */
    public static final class Tag {
        final int id;
        final double tx, roll;

        public Tag(int id, double tx, double roll) {
            this.id = id;
            this.tx = tx;
            this.roll = roll;
        }
    }

    private HiveAim() {}

    /**
     * Average tx of the alliance's upward CELL, or NaN when none is in view. If roll noise lets
     * both CELLS through, the one with more tags in view wins.
     */
    public static double aimTx(List<Tag> tags, boolean red) {
        int c = bestCell(tags, red);
        if (c < 0) return Double.NaN;
        double sum = 0;
        int n = 0;
        for (Tag t : tags) if (inCell(t, c)) { sum += t.tx; n++; }
        return sum / n;
    }

    /** The alliance's upward CELL with the most tags in view (0-3), or -1. */
    static int bestCell(List<Tag> tags, boolean red) {
        int[] n = new int[4];
        for (Tag t : tags)
            if (t.id >= 30 && t.id <= 45 && (t.id <= 37) == red && Math.abs(t.roll) < 90) n[(t.id - 30) / 4]++;
        int best = -1;
        for (int c = 0; c < 4; c++) if (n[c] > 0 && (best < 0 || n[c] > n[best])) best = c;
        return best;
    }

    private static boolean inCell(Tag t, int cell) {
        return t.id >= 30 && t.id <= 45 && (t.id - 30) / 4 == cell && Math.abs(t.roll) < 90;
    }

    /**
     * aimTx that holds steady when tags drop in and out of view. A plain average jumps by a few
     * degrees whenever one of the 4 tags flickers, and the turret chases it. This remembers where
     * each tag sits relative to the CELL's center, learned from frames that see all 4, and
     * estimates the center from whichever tags are visible.
     */
    public static final class Steady {
        private final double[] offset = new double[16];
        private final boolean[] known = new boolean[16];
        private int cell = -1, lastCount = 0;

        /** Tags of the chosen CELL seen in the last call. */
        public int lastCount() { return lastCount; }

        public double aimTx(List<Tag> tags, boolean red) {
            int c = bestCell(tags, red);
            lastCount = 0;
            if (c < 0) return Double.NaN;
            if (c != cell) { // a TIP swaps which CELL is up: offsets of the old one don't apply
                java.util.Arrays.fill(known, false);
                cell = c;
            }
            double sum = 0;
            boolean allKnown = true;
            for (Tag t : tags) if (inCell(t, c)) {
                sum += t.tx;
                lastCount++;
                allKnown &= known[t.id - 30];
            }
            double mean = sum / lastCount;
            if (lastCount == 4) {
                // offsets in tx degrees change as the robot drives closer, so keep following them
                for (Tag t : tags) if (inCell(t, c)) {
                    int i = t.id - 30;
                    double off = t.tx - mean;
                    offset[i] = known[i] ? offset[i] + 0.2 * (off - offset[i]) : off;
                    known[i] = true;
                }
                return mean;
            }
            if (!allKnown) return mean;
            double est = 0;
            for (Tag t : tags) if (inCell(t, c)) est += t.tx - offset[t.id - 30];
            return est / lastCount;
        }
    }
}
