package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Intake/indexer motor + transfer motor. Knows nothing about the flywheel:
 * the OpMode decides whether shooting is allowed and passes that in.
 */
public class Feeder {
    private final DcMotor intake, transfer;

    public Feeder(HardwareMap hw) {
        intake = initMotor(hw, INTAKE, INTAKE_REVERSED);
        transfer = initMotor(hw, TRANSFER, TRANSFER_REVERSED);
    }

    private static DcMotor initMotor(HardwareMap hw, String name, boolean reversed) {
        DcMotor m = Hw.get(hw, DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Push balls into the flywheel. */
    public void feed() {
        intake.setPower(INDEX_FEED_POWER);
        transfer.setPower(TRANSFER_FEED_POWER);
    }

    /** Not shooting: intake at the given power, transfer holds balls back. */
    public void intake(double power) {
        intake.setPower(power);
        transfer.setPower(0);
    }

    /** Test only: each motor separately. */
    public void testPowers(double intakePower, double transferPower) {
        intake.setPower(intakePower);
        transfer.setPower(transferPower);
    }

    public void stop() { testPowers(0, 0); }
}
