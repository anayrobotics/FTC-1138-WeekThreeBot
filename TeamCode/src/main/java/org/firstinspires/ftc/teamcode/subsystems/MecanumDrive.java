package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Hw;

/** Four mecanum motors. Knows nothing about sensors: heading is passed in. */
public class MecanumDrive {
    private final DcMotor fl, fr, bl, br;

    public MecanumDrive(HardwareMap hw) {
        fl = initMotor(hw, FRONT_LEFT, FRONT_LEFT_REVERSED);
        fr = initMotor(hw, FRONT_RIGHT, FRONT_RIGHT_REVERSED);
        bl = initMotor(hw, BACK_LEFT, BACK_LEFT_REVERSED);
        br = initMotor(hw, BACK_RIGHT, BACK_RIGHT_REVERSED);
    }

    private static DcMotor initMotor(HardwareMap hw, String name, boolean reversed) {
        DcMotor m = Hw.get(hw, DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Robot-centric. forward/left/turnLeft in -1..1. +turnLeft = counter-clockwise. */
    public void driveRobot(double forward, double left, double turnLeft) {
        double strafe = left * STRAFE_CORRECTION;
        double flP = forward - strafe - turnLeft;
        double frP = forward + strafe + turnLeft;
        double blP = forward + strafe - turnLeft;
        double brP = forward - strafe + turnLeft;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(flP), Math.abs(frP)),
                Math.max(Math.abs(blP), Math.abs(brP))));
        fl.setPower(flP / max);
        fr.setPower(frP / max);
        bl.setPower(blP / max);
        br.setPower(brP / max);
    }

    /** Field-centric: rotate the driver's stick by the robot heading (radians, + = CCW). */
    public void driveField(double forward, double left, double turnLeft, double headingRad) {
        double cos = Math.cos(-headingRad), sin = Math.sin(-headingRad);
        driveRobot(forward * cos - left * sin, forward * sin + left * cos, turnLeft);
    }

    /** For "Test: Drive Motors": run exactly one wheel. */
    public void testWheel(int i, double power) {
        fl.setPower(i == 0 ? power : 0);
        fr.setPower(i == 1 ? power : 0);
        bl.setPower(i == 2 ? power : 0);
        br.setPower(i == 3 ? power : 0);
    }

    public void stop() {
        driveRobot(0, 0, 0);
    }
}
