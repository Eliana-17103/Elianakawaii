package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Measured launcher profile: distance (in, launcher exit to hive point) -> flywheel RPM and hood SERVO POSITION,
 * plus an optional time of flight. No invented data: get() returns null until a table is pasted in.
 */
public final class Calibration {
    public enum Mode {VELOCITY_ONLY, HOOD_ONLY, BOTH}

    public enum Ball {POLLEN, NECTAR}

    // ===================== PASTE FROM LauncherCalibrationV3 (NECTAR) =====================
    // Replace the four lines below with the four lines the calibration OpMode prints (or build them from
    // /sdcard/FIRST/LauncherCal.csv: distance_in, rpm_set, hood_servo, tof_s). At least 2 points, distances all different.
    // tof may be left empty ({}) or contain Double.NaN: it is only used when RobotConfig.Tuning.USE_TOF is true.
    static final class Nectar {
        static final double[]
                distances = {},
                rpm       = {},
                hoodServo = {},
                tof       = {};
    }
    // =====================================================================================

    /** rpm and hood are always present; tof is null when the flight-time model is off (stationary shots only). */
    public final LaunchTable rpm, hood, tof;
    public final double referenceZ, releaseZ;

    private static String lastError = "not built yet";

    /**
     * @param hoodPositions raw hood servo positions (HOOD_MIN..HOOD_MAX)
     * @param timesOfFlight seconds, or null for no flight-time model
     */
    public Calibration(Mode mode, double referenceZ, double releaseZ, double[] distances, double[] hoodPositions, double[] flywheelVelocities, double[] timesOfFlight) {
        if (!Double.isFinite(referenceZ) || !Double.isFinite(releaseZ))
            throw new IllegalArgumentException("heights");
        if (distances.length < 2)
            throw new IllegalArgumentException("need at least 2 points (have " + distances.length + ")");
        if (hoodPositions.length != distances.length || flywheelVelocities.length != distances.length
                || (timesOfFlight != null && timesOfFlight.length != distances.length))
            throw new IllegalArgumentException("array lengths differ");
        for (int i = 0; i < distances.length; i++) {
            if (!Double.isFinite(distances[i]) || !Double.isFinite(hoodPositions[i]) || !Double.isFinite(flywheelVelocities[i]))
                throw new IllegalArgumentException("non-finite value at point " + i);
            if (distances[i] <= 0)
                throw new IllegalArgumentException("distance <= 0 at point " + i);
            if (flywheelVelocities[i] < RobotConfig.MIN_RPM || flywheelVelocities[i] > RobotConfig.MAX_RPM)
                throw new IllegalArgumentException("RPM outside MIN_RPM..MAX_RPM at point " + i);
            if (hoodPositions[i] < RobotConfig.HOOD_MIN || hoodPositions[i] > RobotConfig.HOOD_MAX)
                throw new IllegalArgumentException("hood servo outside " + RobotConfig.HOOD_MIN + ".." + RobotConfig.HOOD_MAX + " at point " + i);
            if (timesOfFlight != null && !(timesOfFlight[i] > 0 && timesOfFlight[i] <= 3))
                throw new IllegalArgumentException("TOF not in (0, 3] s at point " + i);
            if (mode == Mode.VELOCITY_ONLY && Math.abs(hoodPositions[i] - hoodPositions[0]) > 1e-6)
                throw new IllegalArgumentException("fixed hood required (VELOCITY_ONLY)");
            if (mode == Mode.HOOD_ONLY && Math.abs(flywheelVelocities[i] - flywheelVelocities[0]) > 1e-6)
                throw new IllegalArgumentException("fixed RPM required (HOOD_ONLY)");
        }
        this.referenceZ = referenceZ;
        this.releaseZ = releaseZ;
        rpm = interp(new LaunchTable(distances, flywheelVelocities));
        hood = interp(new LaunchTable(distances, hoodPositions));
        tof = timesOfFlight == null ? null : interp(new LaunchTable(distances, timesOfFlight));
    }

    public boolean hasTof() {
        return tof != null;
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

    /**
     * The profile, or null (reason in lastError()). Only the NECTAR table exists for now: every ball gets it.
     * The TOF column is used only when RobotConfig.Tuning.USE_TOF and every entry is a real number.
     */
    public static Calibration get(Ball ball, Mode mode) {
        double[] tof = null;
        if (RobotConfig.Tuning.USE_TOF) {
            boolean usable = Nectar.tof.length == Nectar.distances.length;
            for (double t : Nectar.tof) usable &= Double.isFinite(t);
            if (!usable) {
                lastError = "USE_TOF is on but the TOF column is missing or has NaN";
                return null;
            }
            tof = Nectar.tof;
        }
        try {
            Calibration c = new Calibration(mode, RobotConfig.OPENING_Z, RobotConfig.SHOOTER.z,
                    Nectar.distances, Nectar.hoodServo, Nectar.rpm, tof);
            lastError = "";
            return c;
        } catch (IllegalArgumentException e) {
            lastError = e.getMessage();
            return null;
        }
    }

    /** Why the last get() returned null ("" if it succeeded). */
    public static String lastError() {
        return lastError;
    }
}
