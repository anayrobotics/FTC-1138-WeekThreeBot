package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Track the Blue HIVE while shooting preloads, then LEAVE. No HIVE in view = waits 3 s, then shoots straight ahead. */
@Autonomous(name = "Auto Blue: Track + Shoot + Leave", group = "Comp", preselectTeleOp = "TeleOp Blue (tracking)")
public class AutoAimBlue extends AutoAimBase {
    @Override
    protected boolean red() { return false; }
}
