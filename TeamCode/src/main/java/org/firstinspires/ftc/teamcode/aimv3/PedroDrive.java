package org.firstinspires.ftc.teamcode.aimv3;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.*;
import com.pedropathing.math.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
/** Pedro v3.0.2 release API (not main branch). */
public final class PedroDrive {
    private final HeadingControllerPIDF custom = new HeadingControllerPIDF();
    private final Follower follower;
    private final ForesightConfig config;
    public PedroDrive(Follower f, ForesightConfig c) {
        follower = f;
        config = c;
    }
    public ShotSolver.State state() {
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        return new ShotSolver.State(new Vec(p.x(), p.y(), 0), p.heading(), new Vec(v.vx, v.vy, 0), v.omega);
    }
    public void manual(double forward, double strafe, double turn, Double heading) {
        double current = follower.pose().heading();
        if (!Double.isFinite(current)) {
            custom.reset();
            follower.manual(new DrivePowers(0, 0, 0));
            return;
        }
        DrivePowers p = ManualDrive.fieldCentric(forward, strafe * DRIVER_STRAFE_SIGN, turn * DRIVER_TURN_SIGN, current, FIELD_OFFSET_RAD);
        if (heading != null && Double.isFinite(heading)) {
            Vector2D b = config.headingBrakeCoefficients.get();
            if (headingController() == HeadingController.CUSTOM) {
                double turnPower = custom.update(heading, follower.pose().heading(), follower.velocity().omega, b.x(), b.y(), System.nanoTime());
                p = new DrivePowers(p.forward(), p.strafe(), turnPower);
            } else p = ManualDrive.headingLock(follower, config.headingFeedback.get(), p, heading, b.x(), b.y(), HEADING_STRENGTH);
            double t = Double.isFinite(p.turn()) ? Vec.clamp(p.turn(), -1, 1) : 0, l1 = Math.abs(p.forward()) + Math.abs(p.strafe());
            double scale = l1 > 0 ? Math.min(1, (1 - Math.abs(t)) / l1) : 1;
            p = new DrivePowers(p.forward() * scale, p.strafe() * scale, t);
        } else custom.reset();
        follower.manual(p);
    }
    public void update() {
        follower.update();
    }
    public void stop() {
        follower.manual(new DrivePowers(0, 0, 0));
        follower.update();
    }
}