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

    public Result update(Inputs inputs, long nowNs) {
        Result result = new Result();
        ShotSolver.State state = inputs.state, rawState = inputs.raw;
        HiveTargetTracker tracker = inputs.tracker;
        result.aimSettingsOk = aimValid();
        result.aim = inputs.armed && state.finite() && result.aimSettingsOk && !inputs.override;
        result.target = result.aimSettingsOk ? tracker.target(nowNs) : HiveGeometry.nominal(tracker.sign());
        double radius = inputs.ball == Calibration.Ball.NECTAR ? NECTAR_RADIUS : POLLEN_RADIUS;
        long beforeNs = System.nanoTime();
        if (result.aim) {
            if (cachedSign != result.target.sign) {
                invalidate();
                cachedSign = result.target.sign;
            }
            Calibration useCalibration = inputs.aimOnly ? null : inputs.profile;
            if (useCalibration != null && outward()) {
                // Bounded per-loop cost: one slice of the grid pass, then aim with the cached (or center) point.
                if (pass == null && inputs.searchAllowed && (lastSearch == 0 || nowNs - lastSearch >= 1e9 / OPTIMIZER_HZ)) {
                    pass = new ShotSolver.Search();
                    pass.started = nowNs;
                    lastSearch = nowNs;
                }
                if (pass != null && inputs.searchAllowed && ShotSolver.searchSlice(pass, state, result.target, useCalibration, radius, inputs.sotm, (long) (SOLVER_BUDGET_MS * 1e6))) {
                    cachedUV = pass.bestUV();
                    lastPassMs = (nowNs - pass.started) * 1e-6;
                    pass = null;
                }
            }
            result.shot = ShotSolver.solve(state, result.target, useCalibration, radius, inputs.sotm, useCalibration != null && outward() ? cachedUV : null);
            // A vision-corrected geometry can be temporarily infeasible even when odometry is valid.
            HiveGeometry.Cell nominalCell = HiveGeometry.nominal(result.target.sign);
            if (useCalibration != null && !result.shot.valid && result.target.center.sub(nominalCell.center).norm() > .01) {
                ShotSolver.Solution fallbackSolution = ShotSolver.solve(state, nominalCell, useCalibration, radius, inputs.sotm, null);
                if (fallbackSolution.valid) {
                    result.shot = fallbackSolution;
                    result.nominalFallback = true;
                    cachedUV = null;
                }
            }
        }
        result.solveMs = (System.nanoTime() - beforeNs) * 1e-6;
        result.searchPassMs = lastPassMs;
        // Spin authorization depends on odometry/field only, never on aim, vision or heading settings.
        result.allowSpin = inputs.armed && rawState.finite() && inputs.poseConfirmed && FIELD_VERIFIED && !inputs.aimOnly;
        boolean trajectoryValid = result.shot != null && result.shot.valid;
        result.poseFresh = (System.nanoTime() - inputs.sampledAt) * 1e-9 <= MAX_POSE_AGE_S;
        result.motionReady = result.poseFresh && trajectoryValid && ShotSolver.ready(state, result.shot, inputs.sotm) && Math.abs(rawState.omega) <= MAX_OMEGA && rawState.v.xy() <= (inputs.sotm ? MAX_SPEED : MAX_STATIC_SPEED);
        result.cellReady = tracker.confirmed(nowNs) && (result.nominalFallback || !tracker.settling(nowNs));
        result.feedReady = result.allowSpin && result.aim && result.cellReady && result.motionReady && !inputs.changePending;
        result.gate = !result.aimSettingsOk ? "invalid aim settings" : !inputs.armed ? "aim off" : inputs.override ? "manual turn override" : !rawState.finite() ? "invalid odometry"
                : !result.poseFresh ? "stale odometry sample" : inputs.aimOnly ? "aim only" : !inputs.poseConfirmed || !FIELD_VERIFIED ? "unverified pose/field"
                : !result.cellReady ? "confirm cell / target settling" : !trajectoryValid ? (result.shot == null ? "no shot" : result.shot.reason)
                : !result.motionReady ? "heading / motion error" : inputs.changePending ? "release shoot to apply queued change" : "aim ready";
        return result;
    }
}
