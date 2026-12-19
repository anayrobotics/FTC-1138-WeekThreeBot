package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.util.Hw;

/** goBILDA Pinpoint. Pose is in the Pinpoint frame: X forward, Y left, heading CCW+. */
public class Odometry {
    private final GoBildaPinpointDriver pinpoint;
    private Pose2D pose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0);

    public Odometry(HardwareMap hw) {
        pinpoint = Hw.get(hw, GoBildaPinpointDriver.class, PINPOINT);
        pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                PINPOINT_X_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                                    : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                PINPOINT_Y_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                                    : GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }

    /** Zero XY and recalibrate the IMU. Robot MUST be still. Call only in Auto init / tests. */
    public void resetAll() {
        pinpoint.resetPosAndIMU();
    }

    /** Current facing becomes heading 0 (field-centric "forward"). Keeps XY. */
    public void resetHeading() {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn(), yIn(), AngleUnit.RADIANS, 0));
    }

    /** Call once per loop. Reads the device once; getters below use that reading. */
    public void update() {
        pinpoint.update();
        pose = pinpoint.getPosition();
    }

    public boolean ready() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public String status() {
        return String.valueOf(pinpoint.getDeviceStatus());
    }

    public double headingRad() { return pose.getHeading(AngleUnit.RADIANS); }
    public double headingDeg() { return pose.getHeading(AngleUnit.DEGREES); }
    public double xIn() { return pose.getX(DistanceUnit.INCH); }
    public double yIn() { return pose.getY(DistanceUnit.INCH); }
}
