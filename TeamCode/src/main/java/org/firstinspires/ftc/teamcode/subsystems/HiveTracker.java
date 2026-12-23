package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.Hw;

import java.util.ArrayList;
import java.util.List;

/**
 * Limelight on the turret, keeping it on our alliance's upward HIVE CELL.
 * Plain-SDK port of MainBot2027 Turret.trackHive (turret-limelight branch, "Steady turret tracking").
 * Starting the Limelight only runs the camera: nothing moves until tracking is started after START.
 */
public class HiveTracker {
    /** Mutable so Test 4b can flip it live. Copy the working value into TRACK_SIGN. */
    public static double trackSign = TRACK_SIGN;

    private final Turret turret;
    public final Limelight3A limelight;
    private final HiveAim.Steady aim = new HiveAim.Steady();
    private boolean tracking = false;
    private double lastTx = Double.NaN, lastFrame = Double.NaN, trackStartAngle = Double.NaN;
    private long lastFrameNanos;

    public HiveTracker(HardwareMap hw, Turret turret) {
        this.turret = turret;
        limelight = Hw.get(hw, Limelight3A.class, LIMELIGHT);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start(); // camera only, safe in init
        pushTunables();
    }

    private void pushTunables() {
        turret.ctl.gain = TRACK_GAIN;
        turret.ctl.deadband = TRACK_DEADBAND_DEG;
        turret.ctl.wrapMarginDeg = TRACK_WRAP_MARGIN_DEG;
        turret.ctl.sign = trackSign;
    }

    public boolean isTracking() { return tracking; }

    /** Start following the HIVE. Only frames newer than this moment are used. */
    public void start() {
        LLResult r = limelight.getLatestResult();
        lastFrame = r == null ? Double.NaN : r.getTimestamp();
        lastTx = Double.NaN;
        lastFrameNanos = System.nanoTime();
        trackStartAngle = turret.ctl.angle();
        turret.ctl.startTracking();
        tracking = true;
    }

    /** Stop following; the turret finishes its last move and holds. */
    public void stop() {
        tracking = false;
        lastTx = trackStartAngle = Double.NaN;
    }

    /** Call every loop after Robot.update(). Does nothing unless tracking. */
    public void update(boolean red) {
        if (!tracking) return;
        pushTunables();
        // first command of the OpMode: power the servo so its jump to center starts now
        if (!turret.ctl.powered()) turret.setTargetAngle(turret.ctl.angle());
        long now = System.nanoTime();
        LLResult r = limelight.getLatestResult();
        // Frames are told apart by their own timestamp (getStaleness() resets every SDK poll).
        if (r != null && r.getTimestamp() != lastFrame) {
            lastFrame = r.getTimestamp();
            lastFrameNanos = now;
            lastTx = r.isValid() ? hiveTx(r, red) : Double.NaN;
            if (!Double.isNaN(lastTx)) {
                long captured = now - (long) ((r.getCaptureLatency() + r.getTargetingLatency()) * 1e6);
                turret.ctl.onFrame(lastTx, captured, Turret.zeroOffsetDeg);
            }
        } else if (now - lastFrameNanos > TRACK_MAX_FRAME_AGE_MS * 1_000_000L) {
            lastTx = Double.NaN; // no new frames: camera frozen or unplugged
        }
    }

    /**
     * Tag rotation about the camera axis: ~0 = right-side up, ~180 = upside down. Limelight sends
     * camera-space angles as pitch, yaw, roll, but the SDK's Pose3D reads them as roll, pitch, yaw:
     * Limelight's roll comes out of getYaw(), and getRoll() is really the pitch.
     */
    public static double roll(LLResultTypes.FiducialResult f) {
        return f.getTargetPoseCameraSpace().getOrientation().getYaw(AngleUnit.DEGREES);
    }

    private double hiveTx(LLResult r, boolean red) {
        List<HiveAim.Tag> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            tags.add(new HiveAim.Tag(f.getFiducialId(), f.getTargetXDegrees(), roll(f)));
        }
        return aim.aimTx(tags, red);
    }

    /** A recent frame has the HIVE within TURRET_TOLERANCE_DEG of the crosshair. */
    public boolean onTarget() {
        return !Double.isNaN(lastTx) && Math.abs(lastTx) <= TURRET_TOLERANCE_DEG;
    }

    public void flipSign() {
        trackSign = -trackSign;
        turret.ctl.sign = trackSign;
        turret.ctl.resetSignCheck();
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Tracking", tracking ? "ON" : "off");
        if (turret.ctl.ranAway())
            t.addLine("!! TRACKING TURNED AWAY FROM THE HIVE and stopped: flip TRACK_SIGN (now "
                    + trackSign + ")");
        else if (tracking && Double.isNaN(lastTx) && !turret.ctl.signConfirmed()
                && Math.abs(turret.ctl.angle() - trackStartAngle) >= 4)
            t.addLine("!! Lost the HIVE right after tracking moved: if it turned AWAY, flip TRACK_SIGN");
        if (tracking)
            t.addData("Hive", Double.isNaN(lastTx) ? "not in view (aim with the stick)"
                    : String.format("tx %.1f  %d tags  %s", lastTx, aim.lastCount(), onTarget() ? "ON TARGET" : "off"));
    }

    public void stopVision() { limelight.stop(); }
}
