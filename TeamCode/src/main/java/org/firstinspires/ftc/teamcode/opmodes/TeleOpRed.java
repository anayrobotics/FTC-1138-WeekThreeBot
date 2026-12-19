package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** TeleOp with HIVE tracking for the Red alliance. Plain "TeleOp" = same, no tracking. */
@TeleOp(name = "TeleOp Red (tracking)", group = "Comp")
public class TeleOpRed extends TeleOpMain {
    @Override
    protected Boolean red() { return true; }
}
