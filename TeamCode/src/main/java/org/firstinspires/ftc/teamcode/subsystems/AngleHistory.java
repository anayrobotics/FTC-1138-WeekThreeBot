package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Recent turret angles with timestamps, so a camera frame can be matched to where the turret was
 * when the frame was taken, not where it is now. No SDK types, runs in JUnit.
 */
public final class AngleHistory {
    private final long[] times;
    private final double[] angles;
    private int next = 0, size = 0;

    /** Keeps the last {@code capacity} samples; at one per loop, 64 covers well over the camera lag. */
    public AngleHistory(int capacity) {
        times = new long[capacity];
        angles = new double[capacity];
    }

    public void clear() { next = size = 0; }

    /** Adds a sample. Times must not go backwards. */
    public void add(long nanos, double angle) {
        times[next] = nanos;
        angles[next] = angle;
        next = (next + 1) % times.length;
        if (size < times.length) size++;
    }

    /**
     * Angle at a moment, interpolated between samples. Before the oldest sample gives the oldest
     * angle, after the newest gives the newest. NaN when empty.
     */
    public double at(long nanos) {
        if (size == 0) return Double.NaN;
        int newest = (next - 1 + times.length) % times.length;
        if (nanos >= times[newest]) return angles[newest];
        // walk back from newest to find the pair around nanos
        for (int k = 1; k < size; k++) {
            int older = (newest - k + times.length) % times.length;
            int newer = (older + 1) % times.length;
            if (nanos >= times[older]) {
                long span = times[newer] - times[older];
                if (span == 0) return angles[newer];
                double f = (double) (nanos - times[older]) / span;
                return angles[older] + f * (angles[newer] - angles[older]);
            }
        }
        return angles[(next - size + times.length) % times.length]; // older than everything kept
    }
}
