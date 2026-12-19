package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.HiveAim;
import org.firstinspires.ftc.teamcode.util.Hw;

import java.util.ArrayList;
import java.util.List;

/**
 * Camera only (MainBot2027 HiveVisionTest). Moves NOTHING; works in INIT without pressing START.
 * Point the Limelight at a HIVE and check:
 *   - every tag line shows (IDs 30-45) with its CELL
 *   - upward CELL tags read |roll| < 90 ("UP"), downward CELL tags near +/-180 ("down")
 *   - "red/blue aim tx" follow the upward CELL of that alliance as you pan (+ = right of crosshair)
 */
@TeleOp(name = "Test 4a: HIVE Vision", group = "Test")
public class TestHiveVision extends OpMode {
    private static final String[] CELLS = {"red far", "red audience", "blue audience", "blue far"};
    private Limelight3A limelight;
    private String error;

    @Override
    public void init() {
        try {
            limelight = Hw.get(hardwareMap, Limelight3A.class, LIMELIGHT);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) { error = Hw.reason(e); }
    }

    @Override
    public void init_loop() { loop(); }

    @Override
    public void loop() {
        if (limelight == null) { telemetry.addData("LIMELIGHT FAILED", error); telemetry.update(); return; }
        LLResult r = limelight.getLatestResult();
        telemetry.addData("connected", limelight.isConnected());
        if (r == null || !r.isValid()) {
            telemetry.addLine("no valid result (no tags in view, or wrong pipeline)");
            telemetry.update();
            return;
        }
        telemetry.addData("pipeline", "%d  staleness %d ms", r.getPipelineIndex(), r.getStaleness());
        List<HiveAim.Tag> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            double roll = f.getTargetPoseCameraSpace().getOrientation().getRoll(AngleUnit.DEGREES);
            tags.add(new HiveAim.Tag(id, f.getTargetXDegrees(), roll));
            String cell = id >= 30 && id <= 45 ? CELLS[(id - 30) / 4] : "not HIVE";
            telemetry.addData("tag " + id, "%s  tx %.1f  ty %.1f  roll %.0f  %s", cell,
                    f.getTargetXDegrees(), f.getTargetYDegrees(), roll, Math.abs(roll) < 90 ? "UP" : "down");
        }
        telemetry.addData("red aim tx", fmt(HiveAim.aimTx(tags, true)));
        telemetry.addData("blue aim tx", fmt(HiveAim.aimTx(tags, false)));
        telemetry.update();
    }

    @Override
    public void stop() { if (limelight != null) limelight.stop(); }

    private static String fmt(double tx) {
        return Double.isNaN(tx) ? "no upward CELL" : String.format("%.1f deg", tx);
    }
}
