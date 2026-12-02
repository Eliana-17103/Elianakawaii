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
    public static double limitBraking(double turnPower, double angularVelocity, double headingError, double maxBraking) {
        boolean opposesMotion = turnPower * angularVelocity < 0, movingTowardTarget = angularVelocity * headingError > 0;
        return opposesMotion && movingTowardTarget ? Control.clampBrakingPower(turnPower, angularVelocity, maxBraking) : turnPower;
    }

    public static double turn(Follower follower, ForesightConfig config, double targetHeading, double strengthMultiplier) {
        double currentHeading = follower.pose().heading(), angularVelocity = follower.velocity().omega;
        if (!Double.isFinite(targetHeading) || !Double.isFinite(currentHeading) || !Double.isFinite(angularVelocity))
            return 0;
        Vector2D brakeCoeffs = config.headingBrakeCoefficients.get();
        double brakeDist = brakeCoeffs.x() * angularVelocity +
                brakeCoeffs.y() * angularVelocity * angularVelocity * Math.signum(angularVelocity);
        double errorWithBrake = Angle.normalizeSigned(Angle.normalizeSigned(targetHeading - currentHeading) - brakeDist);
        double turnPower = config.headingFeedback.get().calculate(0, errorWithBrake) * strengthMultiplier;
        turnPower = limitBraking(turnPower, angularVelocity, Angle.normalizeSigned(targetHeading - currentHeading), MAX_BRAKING_TURN);
        return Double.isFinite(turnPower) ? Math.max(-1, Math.min(1, turnPower)) : 0;
    }
}
