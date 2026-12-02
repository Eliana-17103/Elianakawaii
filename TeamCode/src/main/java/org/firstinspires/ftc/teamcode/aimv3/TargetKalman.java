package org.firstinspires.ftc.teamcode.aimv3;

/**
 * 3D random-walk Kalman filter of stationary opening in raw-odometry world frame.
 * Diagonal covariance, isotropic noise, chi-square gating. Never writes robot pose.
 */
public final class TargetKalman {
    private Vec x;
    private double p;
    private long time;
    public int accepted, rejected;

    public void reset() {
        x = null;
        p = 0;
        time = 0;
        accepted = rejected = 0;
    }

    public boolean update(Vec z, double sigma, long t) {
        if (!z.finite() || !Double.isFinite(sigma) || sigma <= 0 || sigma > RobotConfig.Tuning.VISION_MAX_SIGMA || t <= time)
            return false;
        double r = sigma * sigma;
        if (x == null) {
            x = z;
            p = r;
            time = t;
            accepted++;
            return true;
        }
        p += RobotConfig.Tuning.KALMAN_Q * (t - time) * 1e-9;
        time = t;
        Vec innovation = z.sub(x);
        double s = p + r;
        if (innovation.dot(innovation) / s > RobotConfig.Tuning.KALMAN_GATE) {
            rejected++;
            return false;
        }
        double k = p / s;
        x = x.add(innovation.mul(k));
        p = (1 - k) * p;
        accepted++;
        return true;
    }

    public Vec estimate() {
        return x;
    }

    public double sigma() {
        return x == null ? Double.POSITIVE_INFINITY : Math.sqrt(p);
    }
}
