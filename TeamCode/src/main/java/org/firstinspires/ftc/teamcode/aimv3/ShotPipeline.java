package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * OpMode-independent aim/solve/gate step. TeleOp and Autonomous call update() once per loop and pass
 * the Result to LauncherController.update(...) and the drive's heading target. No hardware access.
 */
public final class ShotPipeline {
    public static final class Result {
        public ShotSolver.Solution shot;
        public HiveGeometry.Cell target;
        public boolean aim, allowSpin, feedReady, poseFresh, motionReady, cellReady, nominalFallback, aimSettingsOk;
        public double solveMs, searchPassMs = Double.NaN;
        public String gate = "idle";

        /**
         * Heading for the drive, or null when not aiming.
         */
        public Double heading() {
            return aim && shot != null && Double.isFinite(shot.heading) ? shot.heading : null;
        }
    }

    /**
     * Everything one update needs, by name. Reuse one instance per OpMode and set the fields each loop.
     */
    public static final class Inputs {
        /**
         * Filtered (and, with SOTM, extrapolated) state used for solving.
         */
        public ShotSolver.State state;
        /**
         * Last raw Pedro sample, and when it was taken (System.nanoTime).
         */
        public ShotSolver.State raw;
        public long sampledAt;
        public HiveTargetTracker tracker;
        /**
         * Calibration for the current ball; null = no auto-shot (aim still works).
         */
        public Calibration profile;
        public Calibration.Ball ball = Calibration.Ball.POLLEN;
        /**
         * Driver/Auto wants to aim and shoot (TeleOp: aim toggle on).
         */
        public boolean armed;
        /**
         * A manual turn override cancels aiming (spin intent unaffected).
         */
        public boolean override;
        /**
         * Shooting on the move: lead the target from robot velocity.
         */
        public boolean sotm;
        /**
         * Aim only: never authorizes the flywheel.
         */
        public boolean aimOnly;
        /**
         * Pose came from Auto or a verified start.
         */
        public boolean poseConfirmed;
        /**
         * A queued ball/mode/fire-mode change blocks new feeding until applied.
         */
        public boolean changePending;
        /**
         * False pauses the outward grid search (while feeding or during a latched volley).
         */
        public boolean searchAllowed = true;
    }

    private Vec cachedUV;
    private long lastSearch;
    private int cachedSign;
    private ShotSolver.Search pass;
    private double lastPassMs = Double.NaN;

    public void invalidate() {
        cachedUV = null;
        lastSearch = 0;
        pass = null;
    }

    public Result update(Inputs in, long now) {
        Result r = new Result();
        ShotSolver.State state = in.state, raw = in.raw;
        HiveTargetTracker tracker = in.tracker;
        r.aimSettingsOk = aimValid();
        r.aim = in.armed && state.finite() && r.aimSettingsOk && !in.override;
        r.target = r.aimSettingsOk ? tracker.target(now) : HiveGeometry.nominal(tracker.sign());
        double radius = in.ball == Calibration.Ball.NECTAR ? NECTAR_RADIUS : POLLEN_RADIUS;
        long before = System.nanoTime();
        if (r.aim) {
            if (cachedSign != r.target.sign) {
                invalidate();
                cachedSign = r.target.sign;
            }
            Calibration use = in.aimOnly ? null : in.profile;
            if (use != null && outward()) {
                // Bounded per-loop cost: one slice of the grid pass, then aim with the cached (or center) point.
                if (pass == null && in.searchAllowed && (lastSearch == 0 || now - lastSearch >= 1e9 / OPTIMIZER_HZ)) {
                    pass = new ShotSolver.Search();
                    pass.started = now;
                    lastSearch = now;
                }
                if (pass != null && in.searchAllowed && ShotSolver.searchSlice(pass, state, r.target, use, radius, in.sotm, (long) (SOLVER_BUDGET_MS * 1e6))) {
                    cachedUV = pass.bestUV();
                    lastPassMs = (now - pass.started) * 1e-6;
                    pass = null;
                }
            }
            r.shot = ShotSolver.solve(state, r.target, use, radius, in.sotm, use != null && outward() ? cachedUV : null);
            // A vision-corrected geometry can be temporarily infeasible even when odometry is valid.
            HiveGeometry.Cell nominal = HiveGeometry.nominal(r.target.sign);
            if (use != null && !r.shot.valid && r.target.center.sub(nominal.center).norm() > .01) {
                ShotSolver.Solution fallback = ShotSolver.solve(state, nominal, use, radius, in.sotm, null);
                if (fallback.valid) {
                    r.shot = fallback;
                    r.nominalFallback = true;
                    cachedUV = null;
                }
            }
        }
        r.solveMs = (System.nanoTime() - before) * 1e-6;
        r.searchPassMs = lastPassMs;
        // Spin authorization depends on odometry/field only, never on aim, vision or heading settings.
        r.allowSpin = in.armed && raw.finite() && in.poseConfirmed && FIELD_VERIFIED && !in.aimOnly;
        boolean trajectory = r.shot != null && r.shot.valid;
        r.poseFresh = (System.nanoTime() - in.sampledAt) * 1e-9 <= MAX_POSE_AGE_S;
        r.motionReady = r.poseFresh && trajectory && ShotSolver.ready(state, r.shot, in.sotm) && Math.abs(raw.omega) <= MAX_OMEGA && raw.v.xy() <= (in.sotm ? MAX_SPEED : MAX_STATIC_SPEED);
        r.cellReady = tracker.confirmed(now) && (r.nominalFallback || !tracker.settling(now));
        r.feedReady = r.allowSpin && r.aim && r.cellReady && r.motionReady && !in.changePending;
        r.gate = !r.aimSettingsOk ? "invalid aim settings" : !in.armed ? "aim off" : in.override ? "manual turn override" : !raw.finite() ? "invalid odometry"
                : !r.poseFresh ? "stale odometry sample" : in.aimOnly ? "aim only" : !in.poseConfirmed || !FIELD_VERIFIED ? "unverified pose/field"
                : !r.cellReady ? "confirm cell / target settling" : !trajectory ? (r.shot == null ? "no shot" : r.shot.reason)
                : !r.motionReady ? "heading / motion error" : in.changePending ? "release shoot to apply queued change" : "aim ready";
        return r;
    }
}
