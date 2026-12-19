package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Hardware lookup that does NOT crash the OpMode when a device is missing from the config.
 * A missing device makes only its subsystem null; everything else still runs.
 */
public final class Hw {
    private Hw() {}

    /** Throws MissingDevice with the config name if it isn't there. */
    public static <T> T get(HardwareMap hw, Class<T> cls, String name) {
        T dev = hw.tryGet(cls, name);
        if (dev == null) throw new MissingDevice(name, cls);
        return dev;
    }

    public static class MissingDevice extends RuntimeException {
        public MissingDevice(String name, Class<?> cls) {
            super("'" + name + "' (" + cls.getSimpleName() + ") not in config");
        }
    }

    /** Short reason string for telemetry. */
    public static String reason(Throwable t) {
        String m = t.getMessage();
        return t.getClass().getSimpleName() + (m == null ? "" : ": " + m);
    }
}
