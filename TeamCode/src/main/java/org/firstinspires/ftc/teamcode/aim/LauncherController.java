package org.firstinspires.ftc.teamcode.aim;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.function.DoubleSupplier;

/**
 * Sets hood + flywheel from distance using LaunchTable. ShotMode lets you A/B test strategies on the same data:
 *   VELOCITY_ONLY : flywheel RPM from table, hood fixed at FIXED_HOOD_DEG
 *   HOOD_ONLY     : hood from table, flywheel fixed at FIXED_RPM
 *   BOTH          : both from tables
 */
public final class LauncherController {
    public enum ShotMode { VELOCITY_ONLY, HOOD_ONLY, BOTH }

    // ---- Hardware constants: SET THESE ----
    private static final double TICKS_PER_REV = 28.0;      // flywheel encoder ticks per FLYWHEEL revolution
    private static final double HOOD_MIN_DEG = 40.0,  HOOD_MAX_DEG = 80.0;      // mechanical limits
    private static final double HOOD_SERVO_AT_MIN = 0.0, HOOD_SERVO_AT_MAX = 1.0; // servo pos at those angles (linear)
    private static final double FIXED_HOOD_DEG = 65.0;     // used in VELOCITY_ONLY
    private static final double FIXED_RPM = 3000.0;        // used in HOOD_ONLY

    // ---- Anti-jitter / readiness ----
    private static final double RPM_SETPOINT_DEADBAND = 15.0;  // ignore setpoint changes smaller than this
    private static final double HOOD_DEADBAND_DEG = 0.3;
    private static final double RPM_TOL = 60.0;
    private static final long READY_HOLD_MS = 120;             // RPM must stay in tolerance this long
    private static final long HOOD_SETTLE_MS = 250;            // servos give no feedback: wait after any move

    private final DcMotorEx flywheel;
    private final Servo hood;
    private final LaunchTable hoodTable = new LaunchTable(LauncherData.DIST_IN, LauncherData.HOOD_DEG);
    private final LaunchTable rpmTable  = new LaunchTable(LauncherData.DIST_IN, LauncherData.RPM);
    private final LaunchTable tofTable  = LauncherData.TOF_S == null ? null
            : new LaunchTable(LauncherData.DIST_IN, LauncherData.TOF_S);
    /** launch angle above horizontal = hood table angle + this. Adjust if your "hood angle" isn't the launch angle. */
    private static final double HOOD_TO_LAUNCH_ANGLE_OFFSET_DEG = 0.0;

    private ShotMode mode = ShotMode.BOTH;
    private boolean inRange;
    private double targetRpm, targetHoodDeg = Double.NaN;
    private long hoodMovedMs, inTolSinceMs;

    public LauncherController(DcMotorEx flywheel, Servo hood) {
        this.flywheel = flywheel;
        this.hood = hood;
    }

    public void setMode(ShotMode m) { mode = m; }
    public ShotMode mode() { return mode; }
    public void setInterpolation(LaunchTable.Mode m) {
        for (LaunchTable t : new LaunchTable[]{hoodTable, rpmTable}) {
            if (m == LaunchTable.Mode.LINEAR) t.useLinear();
            else if (m == LaunchTable.Mode.POLY) t.usePoly(2);
            else t.usePchip();
        }
    }
    public double targetRpm() { return targetRpm; }
    public double targetHoodDeg() { return targetHoodDeg; }
    public double measuredRpm() { return flywheel.getVelocity() * 60.0 / TICKS_PER_REV; }
    public boolean distanceInRange() { return inRange; }

    /** Call every loop with the aim distance. */
    public void update(double distanceIn) {
        if (LauncherData.PLACEHOLDER) { flywheel.setVelocity(0); return; }   // safety: dummy data

        inRange = rpmTable.inRange(distanceIn);
        double hoodDeg = mode == ShotMode.VELOCITY_ONLY ? FIXED_HOOD_DEG : hoodTable.get(distanceIn);
        double rpm     = mode == ShotMode.HOOD_ONLY     ? FIXED_RPM      : rpmTable.get(distanceIn);
        hoodDeg = Math.max(HOOD_MIN_DEG, Math.min(HOOD_MAX_DEG, hoodDeg));

        if (Double.isNaN(targetHoodDeg) || Math.abs(hoodDeg - targetHoodDeg) > HOOD_DEADBAND_DEG) {
            targetHoodDeg = hoodDeg;
            double f = (hoodDeg - HOOD_MIN_DEG) / (HOOD_MAX_DEG - HOOD_MIN_DEG);
            hood.setPosition(HOOD_SERVO_AT_MIN + f * (HOOD_SERVO_AT_MAX - HOOD_SERVO_AT_MIN));
            hoodMovedMs = System.currentTimeMillis();
        }
        if (Math.abs(rpm - targetRpm) > RPM_SETPOINT_DEADBAND) targetRpm = rpm;
        flywheel.setVelocity(targetRpm * TICKS_PER_REV / 60.0);

        long now = System.currentTimeMillis();
        if (Math.abs(measuredRpm() - targetRpm) > RPM_TOL) inTolSinceMs = 0;
        else if (inTolSinceMs == 0) inTolSinceMs = now;
    }

    public void stop() { flywheel.setVelocity(0); targetRpm = 0; inTolSinceMs = 0; targetHoodDeg = Double.NaN; }

    /** True when it's safe to feed: real data, in range, RPM stable, hood settled. */
    public boolean isReady() {
        if (LauncherData.PLACEHOLDER || !inRange || targetRpm <= 0) return false;
        long now = System.currentTimeMillis();
        return inTolSinceMs != 0 && now - inTolSinceMs >= READY_HOLD_MS && now - hoodMovedMs >= HOOD_SETTLE_MS;
    }

    /** Time of flight (s) for a stationary shot at this distance. Used by ShotCompensator. */
    public double tof(double distanceIn) {
        if (tofTable != null) return tofTable.get(distanceIn);
        // Ballistic fallback: t = sqrt(2 (d tan(a) - dh) / g), independent of exit speed.
        double hoodDeg = mode == ShotMode.VELOCITY_ONLY ? FIXED_HOOD_DEG : hoodTable.get(distanceIn);
        double a = Math.toRadians(hoodDeg + HOOD_TO_LAUNCH_ANGLE_OFFSET_DEG);
        double dh = LauncherData.TARGET_HEIGHT_IN - LauncherData.LAUNCH_HEIGHT_IN;
        double arg = 2.0 * (distanceIn * Math.tan(a) - dh) / 386.09;   // g in in/s^2
        return Math.sqrt(Math.max(arg, 0.0025));                      // floor at 50 ms
    }

    /** Hold-to-spin Ivy command; pass aim::getShooterDistanceIn. */
    public Command track(DoubleSupplier distanceIn) {
        return Command.build()
                .setExecute(() -> update(distanceIn.getAsDouble()))
                .setDone(() -> false)
                .setEnd(c -> stop())
                .requiring(this);
    }
}
