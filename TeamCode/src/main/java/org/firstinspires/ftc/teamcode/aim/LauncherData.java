package org.firstinspires.ftc.teamcode.aim;

/**
 * Your calibration points. Distances are measured the SAME way the robot computes them at runtime:
 * HiveAutoAim.getShooterDistanceIn() (shooter exit point -> aim point). Easiest method: park at each spot,
 * hold X, read that telemetry value, tune a shot that goes in reliably, and record (distance, hood, rpm).
 *
 * !!! The numbers below are DUMMY values so the code compiles. !!!
 * LauncherController refuses to spin the flywheel while PLACEHOLDER is true.
 * Replace the arrays with real data, then set PLACEHOLDER = false.
 */
public final class LauncherData {
    private LauncherData() {}

    public static final boolean PLACEHOLDER = true;

    //                                        1     2     3     4     5     6     7     8     9    10
    public static final double[] DIST_IN  = { 30,   42,   54,   66,   78,   90,  102,  114,  126,  138 };
    public static final double[] HOOD_DEG = { 70,   69,   68,   67,   66,   65,   64,   63,   62,   61 };   // DUMMY
    public static final double[] RPM      = {2000, 2150, 2300, 2450, 2600, 2750, 2900, 3050, 3200, 3350 };   // DUMMY

    // ---- Time of flight (needed for shoot-on-the-move) ----
    /** Preferred: measured TOF per calibration point (s), same order as DIST_IN. Get it from 120/240 fps phone video
     *  (frame of release -> frame entering the cell). Leave null to use the ballistic estimate instead. */
    public static final double[] TOF_S = null;

    /** Used only for the ballistic fallback (TOF_S == null). Heights above the floor, inches. DUMMY/VERIFY. */
    public static final double LAUNCH_HEIGHT_IN = 14.0;
    public static final double TARGET_HEIGHT_IN = 46.0;
}
