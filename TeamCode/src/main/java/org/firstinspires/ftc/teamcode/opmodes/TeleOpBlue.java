package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** TeleOp with HIVE tracking for the Blue alliance. Plain "TeleOp" = same, no tracking. */
@TeleOp(name = "TeleOp Blue (tracking)", group = "Comp")
public class TeleOpBlue extends TeleOpMain {
    @Override
    protected Boolean red() { return false; }
}
