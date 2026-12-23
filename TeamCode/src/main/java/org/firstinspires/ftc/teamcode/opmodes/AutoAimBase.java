package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/** AutoShootLeave + Limelight tracking during spin-up and feeding. */
public abstract class AutoAimBase extends AutoShootLeave {
    protected abstract boolean red();

    @Override
    protected AutoSteps makeSteps(Robot robot) {
        return new AutoSteps(this, robot) {
            @Override
            protected void beforeShotLoop() {
                if (robot.tracker != null) {
                    robot.tracker.update(red());
                    robot.tracker.addTelemetry(telemetry);
                }
            }

            // atTarget() too: the HIVE can cross the crosshair while the turret is still swinging
            @Override
            protected boolean aimReady() {
                return robot.tracker == null || (robot.tracker.onTarget() && robot.turret.atTarget());
            }
        };
    }

    @Override
    protected void onStart(Robot robot) {
        super.onStart(robot); // turret to 0 (first command)
        if (robot.tracker != null) robot.tracker.start();
    }

    @Override
    protected void afterShoot(Robot robot) {
        if (robot.tracker != null) robot.tracker.stop();
        if (robot.turret != null) robot.turret.setTargetAngle(0);
    }
}
