package org.firstinspires.ftc.teamcode.aimv3;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.*;
import com.pedropathing.math.*;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Pedro v3.0.2 release API (not main branch).
 */
public final class PedroDrive {
    private final Follower follower;
    private final ForesightConfig config;

    public PedroDrive(Follower follower, ForesightConfig config) {
        this.follower = follower;
        this.config = config;
    }

    public ShotSolver.State state() {
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        return new ShotSolver.State(new Vec(pose.x(), pose.y(), 0), pose.heading(), new Vec(velocity.vx, velocity.vy, 0), velocity.omega);
    }

    public void manual(double forward, double strafe, double turn, Double heading) {
        double currentHeading = follower.pose().heading();
        if (!Double.isFinite(currentHeading)) {
            follower.manual(new DrivePowers(0, 0, 0));
            return;
        }
        DrivePowers drivePowers = ManualDrive.fieldCentric(forward, strafe * DRIVER_STRAFE_SIGN, turn * DRIVER_TURN_SIGN, currentHeading, FIELD_OFFSET_RAD);
        if (heading != null && Double.isFinite(heading)) {
            drivePowers = new DrivePowers(drivePowers.forward(), drivePowers.strafe(), HeadingLock.turn(follower, config, heading, HEADING_STRENGTH)); // 3.0.2 clamp bug avoided
            double turnPower = Double.isFinite(drivePowers.turn()) ? Vec.clamp(drivePowers.turn(), -1, 1) : 0, l1Norm = Math.abs(drivePowers.forward()) + Math.abs(drivePowers.strafe());
            double scale = l1Norm > 0 ? Math.min(1, (1 - Math.abs(turnPower)) / l1Norm) : 1;
            drivePowers = new DrivePowers(drivePowers.forward() * scale, drivePowers.strafe() * scale, turnPower);
        }
        follower.manual(drivePowers);
    }

    public void update() {
        follower.update();
    }

    public void stop() {
        follower.manual(new DrivePowers(0, 0, 0));
        follower.update();
    }
}
