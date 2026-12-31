package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp One Driver Red (tracking)", group = "Comp")
public class TeleOpOneDriverRed extends TeleOpOneDriver {
    @Override
    protected Boolean red() { return true; }
}
