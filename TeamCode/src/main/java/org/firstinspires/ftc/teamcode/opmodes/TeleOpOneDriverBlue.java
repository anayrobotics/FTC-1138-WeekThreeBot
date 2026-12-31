package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp One Driver Blue (tracking)", group = "Comp")
public class TeleOpOneDriverBlue extends TeleOpOneDriver {
    @Override
    protected Boolean red() { return false; }
}
