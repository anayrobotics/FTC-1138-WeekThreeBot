package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Track the Red HIVE while shooting preloads, then LEAVE. No HIVE in view = waits 3 s, then shoots straight ahead. */
@Autonomous(name = "Auto Red: Track + Shoot + Leave", group = "Comp", preselectTeleOp = "TeleOp Red (tracking)")
public class AutoAimRed extends AutoAimBase {
    @Override
    protected boolean red() { return true; }
}
