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

    public Vec add(Vec other) {
        return new Vec(x + other.x, y + other.y, z + other.z);
    }

    public Vec sub(Vec other) {
        return new Vec(x - other.x, y - other.y, z - other.z);
    }

    public Vec mul(double scalar) {
        return new Vec(scalar * x, scalar * y, scalar * z);
    }

    public double dot(Vec other) {
        return x * other.x + y * other.y + z * other.z;
    }

    public double norm() {
        return Math.sqrt(dot(this));
    }

    public double xy() {
        return Math.hypot(x, y);
    }

    public Vec yaw(double angleRad) {
        double cosAngle = Math.cos(angleRad), sinAngle = Math.sin(angleRad);
        return new Vec(cosAngle * x - sinAngle * y, sinAngle * x + cosAngle * y, z);
    }

    public Vec pitch(double angleRad) {
        double cosAngle = Math.cos(angleRad), sinAngle = Math.sin(angleRad);
        return new Vec(cosAngle * x - sinAngle * z, y, sinAngle * x + cosAngle * z);
    }

    public boolean finite() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
    }

    public static double wrap(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
