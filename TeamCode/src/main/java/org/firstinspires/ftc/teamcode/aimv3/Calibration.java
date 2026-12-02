package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Separate measured profiles for each ball and mode. No invented data.
 */
public final class Calibration {
    public enum Mode {VELOCITY_ONLY, HOOD_ONLY, BOTH}

    public enum Ball {POLLEN, NECTAR}

    public final LaunchTable rpm, hood, tof;
    public final double referenceZ, releaseZ;

    public Calibration(Mode mode, double referenceZ, double releaseZ, double[] d, double[] h, double[] r, double[] t) {
        if (!Double.isFinite(referenceZ) || !Double.isFinite(releaseZ))
            throw new IllegalArgumentException("heights");
        if (d.length < 2 || h.length != d.length || r.length != d.length || t.length != d.length)
            throw new IllegalArgumentException("profile lengths");
        for (int i = 0; i < d.length; i++) {
            if (!Double.isFinite(d[i]) || !Double.isFinite(h[i]) || !Double.isFinite(r[i]) || !Double.isFinite(t[i]))
                throw new IllegalArgumentException("nonfinite profile");
            if (d[i] <= 0 || r[i] < RobotConfig.MIN_RPM || r[i] > RobotConfig.MAX_RPM || h[i] < RobotConfig.HOOD_MIN || h[i] > RobotConfig.HOOD_MAX || t[i] <= 0 || t[i] > 3)
                throw new IllegalArgumentException("calibration limits");
            if (mode == Mode.VELOCITY_ONLY && Math.abs(h[i] - h[0]) > 1e-6)
                throw new IllegalArgumentException("fixed hood required");
            if (mode == Mode.HOOD_ONLY && Math.abs(r[i] - r[0]) > 1e-6)
                throw new IllegalArgumentException("fixed RPM required");
        }
        this.referenceZ = referenceZ;
        this.releaseZ = releaseZ;
        rpm = interp(new LaunchTable(d, r));
        hood = interp(new LaunchTable(d, h));
        tof = interp(new LaunchTable(d, t));
    }

    /**
     * RobotConfig.Tuning.TABLE_INTERP / POLY_DEGREE, read when the profile is built (START or ball/mode change).
     */
    private static LaunchTable interp(LaunchTable table) {
        RobotConfig.Interp m = RobotConfig.Tuning.TABLE_INTERP;
        if (m == RobotConfig.Interp.LINEAR) return table.useLinear();
        if (m == RobotConfig.Interp.POLY) return table.usePoly(RobotConfig.Tuning.POLY_DEGREE);
        return table.usePchip();
    }

    public static Calibration get(Ball ball, Mode mode) {
        // Example format (NOT data): return new Calibration(mode, measuredOpeningZ, measuredExitZ, distances, hoodDegrees, rpm, tofSeconds);
        // Populate one branch per ball+mode. TOF: exit -> center of ball crossing the opening plane.
        return null;
    }
}
