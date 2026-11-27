package org.firstinspires.ftc.teamcode.aim;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.aim.HiveGeometry.AimPoint;
import org.firstinspires.ftc.teamcode.aim.HiveGeometry.Alliance;

import java.util.function.DoubleUnaryOperator;

/**
 * Auto-aim at the hive, optionally compensating for robot motion (shoot-on-the-move).
 *
 * Pipeline each loop:
 *   pose -> max-torque aim point L (smoothed)
 *        -> [SOTM] shift to virtual target T' using linear + angular velocity and time of flight
 *        -> heading to T' (PIDF)      and      distance to T' (launcher table key)
 */
public class HiveAutoAim {
    private static final double TURN_SIGN = 1.0;                 // flip if turning the wrong way
    private static final double AIM_POINT_TAU_S = 0.08;          // aim-point low-pass
    /** Shooter exit point relative to robot center, robot frame (in). MEASURE THESE: they matter for SOTM. */
    private static final double SHOOTER_FORWARD_OFFSET_IN = 0.0;
    private static final double SHOOTER_LEFT_OFFSET_IN = 0.0;
    /** Fire-gate: heading error (at predicted launch time) and spin rate limits. */
    private static final double SHOT_HEADING_TOL_RAD = Math.toRadians(2.5);
    private static final double SHOT_MAX_OMEGA = 1.5;            // rad/s
    /** Optional translation slow-down while aiming (1.0 = none). Slower driving = better SOTM accuracy. */
    private static final double ENGAGED_TRANSLATION_SCALE = 1.0;

    private final Follower follower;
    private final HeadingPIDF pidf = new HeadingPIDF();
    private final MotionEstimator motion = new MotionEstimator();
    private final ShotCompensator sotm = new ShotCompensator();
    private DoubleUnaryOperator tof;                              // set via setTimeOfFlight(...)
    private boolean sotmEnabled;

    private Alliance alliance;
    private int upCellSign = 1;
    private double ballRadiusIn = HiveGeometry.POLLEN_RADIUS_IN;

    private boolean engaged, hasAim;
    private double sx, sy, aimTurn, tableDistIn, staticDistIn, leadIn, predErrRad;
    private long lastNanos;

    // telemetry
    public double errDeg, targetDeg, torqueArmIn;
    public boolean feasible = true;

    public HiveAutoAim(Follower follower, Alliance alliance) {
        this.follower = follower;
        this.alliance = alliance;
    }

    // ---- configuration ----
    public HeadingPIDF pidf() { return pidf; }
    public ShotCompensator sotm() { return sotm; }
    public MotionEstimator motion() { return motion; }
    public void setAlliance(Alliance a) { alliance = a; }
    public void setUpCellSign(int s) { upCellSign = s >= 0 ? 1 : -1; }
    public void toggleUpCell() { upCellSign = -upCellSign; }
    public void setProjectileRadius(double r) { ballRadiusIn = r; }
    /** distance(in) -> time of flight (s). Required for SOTM; pass launcher::tof. */
    public void setTimeOfFlight(DoubleUnaryOperator f) { tof = f; }
    public void setSotmEnabled(boolean on) { sotmEnabled = on; }
    public void toggleSotm() { sotmEnabled = !sotmEnabled; }

    // ---- outputs ----
    public boolean isEngaged() { return engaged; }
    public boolean isSotmActive() { return sotmEnabled && tof != null; }
    /** Table key for the launcher: distance to the VIRTUAL target when SOTM is on, else to the real aim point. */
    public double getShooterDistanceIn() { return tableDistIn; }
    public double getStaticDistanceIn() { return staticDistIn; }
    public double getLeadIn() { return leadIn; }
    public double getOmega() { return motion.omega; }
    public double getSpeedInPerS() { return Math.hypot(motion.vx, motion.vy); }
    /** Aimed well enough to feed? Uses heading error PREDICTED to launch time, and limits spin rate. */
    public boolean isAimedForShot() {
        return engaged && Math.abs(predErrRad) < SHOT_HEADING_TOL_RAD && Math.abs(motion.omega) < SHOT_MAX_OMEGA;
    }

    /** Call once per loop right after follower.update(), whether or not aiming is active. */
    public void periodic() {
        Pose p = follower.pose();
        motion.update(p.x(), p.y(), p.heading(), System.nanoTime());
    }

    /** Hold-to-aim Ivy command. Never finishes by itself; cancel it on release. */
    public Command faceHive() {
        return Command.build()
                .setStart(() -> { pidf.reset(); hasAim = false; lastNanos = 0; aimTurn = 0; engaged = true; })
                .setExecute(this::update)
                .setDone(() -> false)
                .setEnd(c -> { engaged = false; aimTurn = 0; pidf.reset(); })
                .requiring(this);
    }

    private void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : (now - lastNanos) * 1e-9;
        lastNanos = now;
        dt = Math.max(0.005, Math.min(0.1, dt));

        Pose p = follower.pose();
        double h = p.heading();

        // 1) static max-torque aim point, smoothed
        AimPoint raw = HiveGeometry.solve(p.x(), p.y(), alliance, upCellSign, ballRadiusIn);
        feasible = raw.feasible;
        torqueArmIn = raw.torqueArmIn;
        if (!hasAim) { sx = raw.x; sy = raw.y; hasAim = true; }
        else {
            double alpha = 1.0 - Math.exp(-dt / AIM_POINT_TAU_S);
            sx += alpha * (raw.x - sx);
            sy += alpha * (raw.y - sy);
        }

        // 2) shooter position and velocity (linear + angular: v_s = v + omega x r)
        double rx = Math.cos(h) * SHOOTER_FORWARD_OFFSET_IN - Math.sin(h) * SHOOTER_LEFT_OFFSET_IN;
        double ry = Math.sin(h) * SHOOTER_FORWARD_OFFSET_IN + Math.cos(h) * SHOOTER_LEFT_OFFSET_IN;
        double shx = p.x() + rx, shy = p.y() + ry;
        double vsx = motion.vx - motion.omega * ry;
        double vsy = motion.vy + motion.omega * rx;

        staticDistIn = Math.hypot(sx - shx, sy - shy);
        double tx = sx, ty = sy, cx = p.x(), cy = p.y();
        tableDistIn = staticDistIn;
        leadIn = 0;

        // 3) shoot-on-the-move: virtual target
        if (isSotmActive()) {
            ShotCompensator.Solution s = sotm.solve(shx, shy, vsx, vsy, sx, sy, tof);
            tx = s.aimX; ty = s.aimY;
            tableDistIn = s.distanceIn;
            leadIn = s.leadIn;
            cx += motion.vx * sotm.latencyS;          // aim from where the robot will be at launch
            cy += motion.vy * sotm.latencyS;
        }

        // 4) heading to hold (with sideways shooter offset correction)
        double dx = tx - cx, dy = ty - cy;
        double dist = Math.max(1.0, Math.hypot(dx, dy));
        double target = Math.atan2(dy, dx)
                - Math.asin(Math.max(-1, Math.min(1, SHOOTER_LEFT_OFFSET_IN / dist)));

        aimTurn = TURN_SIGN * pidf.calculate(target, h, dt);
        targetDeg = Math.toDegrees(HeadingPIDF.wrap(target));
        errDeg = Math.toDegrees(HeadingPIDF.wrap(target - h));
        predErrRad = HeadingPIDF.wrap(target - (h + motion.omega * sotm.latencyS));
    }

    /**
     * Call once per loop. Heading is PIDF-controlled only while faceHive() runs; driver translation always passes
     * through (scaled in magnitude, never re-directed, to leave wheel headroom for the turn).
     */
    public void drive(double forward, double strafe, double manualTurn,
                      boolean robotCentric, double fieldOffsetRad) {
        double turn = engaged ? aimTurn : manualTurn;

        if (engaged) {
            forward *= ENGAGED_TRANSLATION_SCALE;
            strafe  *= ENGAGED_TRANSLATION_SCALE;
            double mag = Math.hypot(forward, strafe);
            if (mag > 1.0) { forward /= mag; strafe /= mag; }
            double l1 = Math.abs(forward) + Math.abs(strafe);
            double budget = Math.max(0.0, 1.0 - Math.abs(turn));
            if (l1 > budget && l1 > 1e-6) {
                double s = budget / l1;
                forward *= s; strafe *= s;
            }
        }

        if (!robotCentric) {
            Pose p = follower.pose();
            double heading = p.heading() - fieldOffsetRad;
            double cos = Math.cos(-heading);
            double sin = Math.sin(-heading);
            double rotatedForward = forward * cos - strafe * sin;
            double rotatedStrafe = forward * sin + strafe * cos;
            forward = rotatedForward;
            strafe = rotatedStrafe;
        }

        follower.manual(forward, strafe, turn);
    }
}

