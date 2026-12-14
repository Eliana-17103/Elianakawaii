package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Measured launcher profile: distance (in, launcher exit to hive point) -> flywheel RPM and hood SERVO POSITION,
 * plus an optional time of flight. No invented data: get() returns null until a table is pasted in.
 */
public final class Calibration {
    public enum Mode {VELOCITY_ONLY, HOOD_ONLY, BOTH}

    public enum Ball {POLLEN, NECTAR}

    // ===================== POLLEN, measured 2026-12-11 with LauncherCalibrationV3 =====================
    // distance = launcher exit -> hive opening center, horizontal inches (same as the solver). Battery 12.2-12.6 V.
    // Merged near-duplicates (two points 0.1 in apart with different RPM would give PCHIP a 200 RPM/in spike):
    //   56.8 in / 2400 + 56.9 in / 2420 (hood .34)  ->  56.85 in / 2410
    //   62.74 in + 62.7 in (2500, hood .36)          ->  62.72 in
    // 80.07 in / 2660 / hood .48 added 2026-12-11 (12.6 V).
    // Outside 21.7-80.07 in the solver refuses the shot (no extrapolation): drive closer/farther or use manual.
    static final class Pollen {
        static final double[]
                distances = {21.70, 27.70, 34.10, 40.01, 46.02, 50.11, 56.85, 62.72, 70.65, 80.07},
                rpm       = {2080,  2240,  2280,  2300,  2360,  2380,  2410,  2500,  2620,  2660},
                hoodServo = {.07,   .12,   .14,   .21,   .29,   .32,   .34,   .36,   .48,   .48},
                tof       = {};
    }

    // ===================== PASTE FROM LauncherCalibrationV3 (NECTAR) =====================
    // Same format as Pollen. Empty = no NECTAR auto-shot (Calibration.get returns null for NECTAR).
    // At least 2 points, distances all different.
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
     * The profile for this ball (POLLEN -> Pollen table, NECTAR -> Nectar table), or null (reason in lastError()).
     * The TOF column is used only when RobotConfig.Tuning.USE_TOF and every entry is a real number.
     */
    public static Calibration get(Ball ball, Mode mode) {
        boolean nectar = ball == Ball.NECTAR;
        double[] distances = nectar ? Nectar.distances : Pollen.distances, hoodServo = nectar ? Nectar.hoodServo : Pollen.hoodServo,
                rpm = nectar ? Nectar.rpm : Pollen.rpm, tofColumn = nectar ? Nectar.tof : Pollen.tof;
        if (distances.length == 0) {
            lastError = "no " + (nectar ? "NECTAR" : "POLLEN") + " table yet";
            return null;
        }
        double[] tof = null;
        if (RobotConfig.Tuning.USE_TOF) {
            boolean usable = tofColumn.length == distances.length;
            for (double t : tofColumn) usable &= Double.isFinite(t);
            if (!usable) {
                lastError = "USE_TOF is on but the TOF column is missing or has NaN";
                return null;
            }
            tof = tofColumn;
        }
        try {
            Calibration c = new Calibration(mode, RobotConfig.OPENING_Z, RobotConfig.SHOOTER.z,
                    distances, hoodServo, rpm, tof);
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
