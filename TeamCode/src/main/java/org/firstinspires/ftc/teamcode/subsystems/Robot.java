package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Hw;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Builds every subsystem independently. If one fails (missing config name, unplugged device),
 * that field is null and its reason is shown on telemetry; the rest of the robot still works.
 * Constructing a Robot never moves anything.
 */
public class Robot {
    public final MecanumDrive drive;   // null if a drive motor is missing
    public final Odometry odo;         // null if Pinpoint is missing
    public final Flywheel flywheel;    // null if the flywheel motor is missing
    public final Feeder feeder;        // null if intake or transfer is missing
    public final Turret turret;        // null if the turret servo is missing
    public final HiveTracker tracker;  // null if Limelight or turret is missing

    private final List<LynxModule> hubs;
    private final Map<String, String> status = new LinkedHashMap<>();

    public Robot(HardwareMap hw) {
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        MecanumDrive d = null;
        try { d = new MecanumDrive(hw); status.put("Drive", "OK"); }
        catch (Exception e) { status.put("Drive", "FAILED " + Hw.reason(e)); }
        drive = d;

        Odometry o = null;
        try { o = new Odometry(hw); status.put("Pinpoint", "OK"); }
        catch (Exception e) { status.put("Pinpoint", "FAILED " + Hw.reason(e)); }
        odo = o;

        Flywheel f = null;
        try { f = new Flywheel(hw); status.put("Flywheel", "OK"); }
        catch (Exception e) { status.put("Flywheel", "FAILED " + Hw.reason(e)); }
        flywheel = f;

        Feeder fd = null;
        try { fd = new Feeder(hw); status.put("Feeder", "OK"); }
        catch (Exception e) { status.put("Feeder", "FAILED " + Hw.reason(e)); }
        feeder = fd;

        Turret tu = null;
        try { tu = new Turret(hw); status.put("Turret", "OK"); }
        catch (Exception e) { status.put("Turret", "FAILED " + Hw.reason(e)); }
        turret = tu;

        HiveTracker tr = null;
        if (tu == null) status.put("Limelight", "OFF (no turret)");
        else {
            try { tr = new HiveTracker(hw, tu); status.put("Limelight", "OK"); }
            catch (Exception e) { status.put("Limelight", "FAILED " + Hw.reason(e)); }
        }
        tracker = tr;
    }

    /** Call at the top of every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (odo != null) odo.update();
        if (turret != null) turret.update();
    }

    /** True if Pinpoint exists AND reports READY. */
    public boolean odoReady() {
        return odo != null && odo.ready();
    }

    public void addStatus(Telemetry t) {
        for (Map.Entry<String, String> e : status.entrySet()) t.addData(e.getKey(), e.getValue());
        if (odo != null) t.addData("Pinpoint status", odo.status());
    }

    public void stop() {
        if (drive != null) drive.stop();
        if (flywheel != null) flywheel.stop();
        if (feeder != null) feeder.stop();
        if (tracker != null) { tracker.stop(); tracker.stopVision(); }
    }
}
