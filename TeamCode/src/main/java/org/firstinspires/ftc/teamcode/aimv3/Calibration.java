package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Separate measured profiles for each ball and mode. No invented data.
 */
public final class Calibration {
    public enum Mode {VELOCITY_ONLY, HOOD_ONLY, BOTH}

    public enum Ball {POLLEN, NECTAR}

    public final LaunchTable rpm, hood, tof;
    public final double referenceZ, releaseZ;

    public Calibration(Mode mode, double referenceZ, double releaseZ, double[] distances, double[] hoodAngles, double[] flywheelVelocities, double[] timesOfFlight) {
        if (!Double.isFinite(referenceZ) || !Double.isFinite(releaseZ))
            throw new IllegalArgumentException("heights");
        if (distances.length < 2 || hoodAngles.length != distances.length || flywheelVelocities.length != distances.length || timesOfFlight.length != distances.length)
            throw new IllegalArgumentException("profile lengths");
        for (int i = 0; i < distances.length; i++) {
            if (!Double.isFinite(distances[i]) || !Double.isFinite(hoodAngles[i]) || !Double.isFinite(flywheelVelocities[i]) || !Double.isFinite(timesOfFlight[i]))
                throw new IllegalArgumentException("nonfinite profile");
            if (distances[i] <= 0 || flywheelVelocities[i] < RobotConfig.MIN_RPM || flywheelVelocities[i] > RobotConfig.MAX_RPM || hoodAngles[i] < RobotConfig.HOOD_MIN || hoodAngles[i] > RobotConfig.HOOD_MAX || timesOfFlight[i] <= 0 || timesOfFlight[i] > 3)
                throw new IllegalArgumentException("calibration limits");
            if (mode == Mode.VELOCITY_ONLY && Math.abs(hoodAngles[i] - hoodAngles[0]) > 1e-6)
                throw new IllegalArgumentException("fixed hood required");
            if (mode == Mode.HOOD_ONLY && Math.abs(flywheelVelocities[i] - flywheelVelocities[0]) > 1e-6)
                throw new IllegalArgumentException("fixed RPM required");
        }
        this.referenceZ = referenceZ;
        this.releaseZ = releaseZ;
        rpm = interp(new LaunchTable(distances, flywheelVelocities));
        hood = interp(new LaunchTable(distances, hoodAngles));
        tof = interp(new LaunchTable(distances, timesOfFlight));
    }

    /**
     * RobotConfig.Tuning.TABLE_INTERP / POLY_DEGREE, read when the profile is built (START or ball/mode change).
     */
    private static LaunchTable interp(LaunchTable table) {
        RobotConfig.Interp interpMode = RobotConfig.Tuning.TABLE_INTERP;
        if (interpMode == RobotConfig.Interp.LINEAR) return table.useLinear();
        if (interpMode == RobotConfig.Interp.POLY) return table.usePoly(RobotConfig.Tuning.POLY_DEGREE);
        return table.usePchip();
    }

    public static Calibration get(Ball ball, Mode mode) {
        // Example format (NOT data): return new Calibration(mode, measuredOpeningZ, measuredExitZ, distances, hoodDegrees, rpm, tofSeconds);
        // Populate one branch per ball+mode. TOF: exit -> center of ball crossing the opening plane.
        double[] distances = {};
        double[] hoodAngles = {};
        double[] timeOfFlight = {};
        double[] flywheelVelocities = {};
        return new Calibration (Mode.HOOD_ONLY, 58.3, 12 /*TODO: put in correct launcher value later*/,
                distances,
                hoodAngles,
                flywheelVelocities,
                timeOfFlight
                );
    }
}
