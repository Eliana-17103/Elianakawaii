package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Inches, radians, seconds; robot axes forward/left/up; world axes Pedro.
 */
public final class Vec {
    public final double x, y, z;

    public Vec(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public Vec add(Vec v) {
        return new Vec(x + v.x, y + v.y, z + v.z);
    }

    public Vec sub(Vec v) {
        return new Vec(x - v.x, y - v.y, z - v.z);
    }

    public Vec mul(double k) {
        return new Vec(k * x, k * y, k * z);
    }

    public double dot(Vec v) {
        return x * v.x + y * v.y + z * v.z;
    }

    public double norm() {
        return Math.sqrt(dot(this));
    }

    public double xy() {
        return Math.hypot(x, y);
    }

    public Vec yaw(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new Vec(c * x - s * y, s * x + c * y, z);
    }

    public Vec pitch(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new Vec(c * x - s * z, y, s * x + c * z);
    }

    public boolean finite() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
    }

    public static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    public static double clamp(double v, double a, double b) {
        return Math.max(a, Math.min(b, v));
    }
}
