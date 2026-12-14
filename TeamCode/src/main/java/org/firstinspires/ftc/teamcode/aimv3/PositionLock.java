package org.firstinspires.ftc.teamcode.aimv3;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.math.Matrix;

/**
 * Position-lock drive powers from your TUNED Pedro foresight constants (the translational sibling of HeadingLock):
 * <ul>
 *   <li>forwardTranslational / strafeTranslational: the piecewise P controllers (softer gain under 2.5 in of error,
 *       stronger above), exactly as Pedro uses them;</li>
 *   <li>linearBrakeCoefficients / quadraticBrakeCoefficients: predicted stopping distance from the current velocity,
 *       subtracted from the error so the robot brakes before reaching the lock point instead of overshooting.</li>
 * </ul>
 * Pure (no hardware): returns robot-frame {forward, right} powers. Pedro robot frame: forward = launcher side, +y = left.
 */
public final class PositionLock {
    private PositionLock() {
    }

    /**
     * @param errX     lock x minus robot x (Pedro field frame, inches)
     * @param errY     lock y minus robot y
     * @param velX     robot velocity, Pedro field frame (in/s)
     * @param velY     robot velocity, Pedro field frame (in/s)
     * @param heading  Pedro heading (radians, CCW+)
     * @param strength multiplier on the tuned output (1 = Pedro's own gains)
     * @param maxPower cap on the translation power vector (0..1)
     * @param tol      inside this error (inches), with the robot nearly still, output {0, 0}
     * @return {forward, right} drive powers in the robot frame
     */
    public static double[] powers(ForesightConfig config, double errX, double errY, double velX, double velY, double heading,
                                  double strength, double maxPower, double tol) {
        if (!Double.isFinite(errX) || !Double.isFinite(errY) || !Double.isFinite(heading)) return new double[]{0, 0};
        double vx = Double.isFinite(velX) ? velX : 0, vy = Double.isFinite(velY) ? velY : 0;
        if (Math.hypot(errX, errY) < tol && Math.hypot(vx, vy) < 2) return new double[]{0, 0};
        double c = Math.cos(heading), s = Math.sin(heading);
        // Field -> robot frame (forward = (cos h, sin h), left = (-sin h, cos h)).
        double errF = errX * c + errY * s, errL = -errX * s + errY * c;
        double velF = vx * c + vy * s, velL = -vx * s + vy * c;
        Matrix lin = config.linearBrakeCoefficients.get(), quad = config.quadraticBrakeCoefficients.get();
        double brakeF = lin.get(0, 0) * velF + quad.get(0, 0) * velF * Math.abs(velF);
        double brakeL = lin.get(1, 1) * velL + quad.get(1, 1) * velL * Math.abs(velL);
        double forward = config.forwardTranslational.get().calculate(0, errF - brakeF) * strength;
        double left = config.strafeTranslational.get().calculate(0, errL - brakeL) * strength;
        double mag = Math.hypot(forward, left), max = Math.max(0, Math.min(1, maxPower));
        if (!Double.isFinite(mag)) return new double[]{0, 0};
        if (mag > max && mag > 0) {
            forward *= max / mag;
            left *= max / mag;
        }
        return new double[]{forward, -left};
    }
}
