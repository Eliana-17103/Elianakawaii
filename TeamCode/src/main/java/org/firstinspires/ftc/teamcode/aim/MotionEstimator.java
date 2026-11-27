package org.firstinspires.ftc.teamcode.aim;

/**
 * Low-passed field-frame linear velocity (in/s) and angular velocity (rad/s, CCW+) from successive poses.
 * Zero SDK dependencies. If you prefer your localizer's own velocity (Pinpoint / follower.getVelocity()),
 * just overwrite vx, vy, omega after calling update() (or instead of it).
 */
public final class MotionEstimator {
    /** Low-pass time constant (s). Smaller = less lag but noisier. 0.03-0.08 is typical. */
    public double tauS = 0.05;

    public double vx, vy, omega;
    private double lastX, lastY, lastH;
    private long lastNs;
    private boolean has;

    public void reset() { has = false; vx = vy = omega = 0; }

    public void update(double x, double y, double heading, long nowNs) {
        if (!has) { lastX = x; lastY = y; lastH = heading; lastNs = nowNs; has = true; return; }
        double dt = (nowNs - lastNs) * 1e-9;
        if (dt < 1e-3) return;                           // ignore duplicate samples
        double a = 1.0 - Math.exp(-dt / tauS);
        vx    += a * ((x - lastX) / dt - vx);
        vy    += a * ((y - lastY) / dt - vy);
        omega += a * (HeadingPIDF.wrap(heading - lastH) / dt - omega);
        lastX = x; lastY = y; lastH = heading; lastNs = nowNs;
    }
}
