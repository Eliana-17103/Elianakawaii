package org.firstinspires.ftc.teamcode.aimv3;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Control;

/**
 * Heading-lock turn power using your tuned Pedro heading controller and brake coefficients.
 * <p>
 * Replaces ManualDrive.headingLock(7 args) from Pedro 3.0.2, which clamps its output to
 * [-0.3, 1.0] so turns in one direction get at most 0.3 x strength. Pedro's main branch
 * fixed this by limiting only power that opposes the current rotation (braking); this class
 * limits braking too, but only while the robot is rotating TOWARD the target (stopping overshoot). When something
 * rotates the robot AWAY from the target (a push, a hit), the restoring power is not limited.
 * <p>
 * Output is in Pedro's convention: positive = increase heading (counter-clockwise).
 */
public final class HeadingLock {
    private HeadingLock() {
    }

    /**
     * Power opposing the current rotation is limited to this (Pedro main uses 0.3).
     */
    public static double MAX_BRAKING_TURN = .3;

    /**
     * Caps power that opposes the rotation only while that rotation is heading toward the target. Pure, testable.
     */
    public static double limitBraking(double power, double omega, double headingError, double maxBraking) {
        boolean opposesMotion = power * omega < 0, movingTowardTarget = omega * headingError > 0;
        return opposesMotion && movingTowardTarget ? Control.clampBrakingPower(power, omega, maxBraking) : power;
    }

    public static double turn(Follower follower, ForesightConfig config, double targetHeading, double strength) {
        double heading = follower.pose().heading(), omega = follower.velocity().omega;
        if (!Double.isFinite(targetHeading) || !Double.isFinite(heading) || !Double.isFinite(omega))
            return 0;
        Vector2D b = config.headingBrakeCoefficients.get();
        double brakeDist = b.x() * omega + b.y() * omega * omega * Math.signum(omega);
        double error = Angle.normalizeSigned(Angle.normalizeSigned(targetHeading - heading) - brakeDist);
        double power = config.headingFeedback.get().calculate(0, error) * strength;
        power = limitBraking(power, omega, Angle.normalizeSigned(targetHeading - heading), MAX_BRAKING_TURN);
        return Double.isFinite(power) ? Math.max(-1, Math.min(1, power)) : 0;
    }
}
