package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.Hw;

/** Velocity-controlled flywheel. Only the flywheel: feeding is in Feeder. */
public class Flywheel {
    private final DcMotorEx motor;
    private double targetRpm = 0;
    private final ElapsedTime sinceCommanded = new ElapsedTime();

    public Flywheel(HardwareMap hw) {
        motor = Hw.get(hw, DcMotorEx.class, FLYWHEEL);
        motor.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
    }

    /** 0 = off (coasts). */
    public void setTargetRpm(double rpm) {
        double r = Math.max(0, Math.min(FLYWHEEL_MAX_RPM, rpm));
        if (r == targetRpm) return; // NaN (after testPower) never equals, so it always re-sends
        if (!(targetRpm > 0)) sinceCommanded.reset();
        targetRpm = r;
        // Off is also a velocity: the SDK drops a setPower(0) sent within 0.5 s of the last one, even
        // if setVelocity ran in between, which would leave the flywheel spinning.
        motor.setVelocity(r * FLYWHEEL_TICKS_PER_REV / 60.0); // back to RUN_USING_ENCODER by itself
    }

    public double getTargetRpm() { return targetRpm; }

    public double getRpm() {
        return motor.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) <= targetRpm * FEED_TOLERANCE;
    }

    /**
     * Commanded for a while but the encoder reads ~0: encoder cable unplugged (motor then runs at
     * full power and gated shooting never feeds) or flywheel jammed. Use force-shoot and check wiring.
     */
    public boolean encoderSuspect() {
        return targetRpm > 0 && sinceCommanded.seconds() > ENCODER_CHECK_S
                && Math.abs(getRpm()) < ENCODER_DEAD_RPM;
    }

    /** Test only: raw power, bypasses velocity control. */
    public void testPower(double power) {
        targetRpm = Double.NaN; // "raw mode": the next setTargetRpm always takes effect
        // In RUN_USING_ENCODER, setPower(1) is only a velocity target of 85% of the configured max.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(power);
    }

    public void stop() { targetRpm = 0; motor.setVelocity(0); }
}
