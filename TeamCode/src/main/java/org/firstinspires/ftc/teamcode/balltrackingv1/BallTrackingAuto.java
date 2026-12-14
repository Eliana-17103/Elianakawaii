package org.firstinspires.ftc.teamcode.balltrackingv1;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.aimv3.HeadingLock;
import org.firstinspires.ftc.teamcode.aimv3.HiveGeometry;
import org.firstinspires.ftc.teamcode.aimv3.HiveTargetTracker;
import org.firstinspires.ftc.teamcode.aimv3.PedroDrive;
import org.firstinspires.ftc.teamcode.aimv3.PoseStorage;
import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;
import org.firstinspires.ftc.teamcode.aimv3.ShotPipeline;
import org.firstinspires.ftc.teamcode.aimv3.ShotSolver;
import org.firstinspires.ftc.teamcode.aimv3.Vec;
import org.firstinspires.ftc.teamcode.biobuzz.AimAssist;
import org.firstinspires.ftc.teamcode.biobuzz.IntakeSystem;
import org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Autonomous pollen hunter.
 * <pre>
 * SWEEP -> SELECT -> ALIGN -> (STAGE, wall balls) -> APPROACH -> CONFIRM -> SELECT ... -> SCORE_DRIVE -> SCORE_AIM -> DONE
 * </pre>
 * SWEEP rotates in place, projecting every Limelight blob into field (X, Y) memory. SELECT picks the reachable ball
 * with the shortest intake-first path. ALIGN turns the INTAKE (rear) toward it, STAGE lines wall balls up straight on,
 * APPROACH drives in with the intake running, CONFIRM waits for a current spike or the lenient timer.
 * Memory keeps updating from every frame, so bumped balls are followed and vanished ones are dropped.
 * At CAPACITY (or no targets / COLLECT_TIMEOUT_S) it drives to the scoring pose and points the LAUNCHER at the Hive.
 * It never spins the flywheel or feeds.
 * <p>
 * Drive: Pedro Follower.manual() (robot-centric powers in Pedro's frame, launcher = forward), heading via aimv3
 * HeadingLock (tuned foresight PID) with biobuzz AimAssist.CoarseTurn for large errors. Intake: biobuzz.IntakeSystem.
 */
@Autonomous(name = "Ball Tracking v1", group = "balltrackingv1")
public final class BallTrackingAuto extends OpMode {
    enum State {SWEEP, SELECT, ALIGN, STAGE, APPROACH, CONFIRM, SCORE_DRIVE, SCORE_AIM, DONE}

    private Follower follower;
    private PedroDrive pedro;
    private IntakeSystem intake;
    private DcMotorEx intakeMotor; // same "intake" motor IntakeSystem drives; only read for current
    private BallTracker tracker;
    private final PossessionDetector possession = new PossessionDetector();
    private final AimAssist.CoarseTurn coarse = new AimAssist.CoarseTurn();
    private final ShotPipeline shotPipeline = new ShotPipeline();
    private final ShotPipeline.Inputs aimIn = new ShotPipeline.Inputs();
    private HiveTargetTracker hive;

    private State state = State.SWEEP;
    private String note = "", poseSource = "";
    private long startNs, stateStartNs, lastLoopNs, sampledAt;
    private ShotSolver.State raw;
    private int count, resweeps;
    private double sweepTurned, sweepLastHeading, scoreSettledS, seatUntilS = -1, lastHeadingErr = Double.NaN, lastAmps = Double.NaN;
    private boolean intakeOn, intakeRequested;

    private TargetMemory.Target active;
    private ApproachPlanner.Plan plan;
    private boolean dirFrozen;
    private double captureX = Double.NaN, captureY = Double.NaN;

    // ============================== lifecycle ==============================

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        follower = Constants.create(hardwareMap);
        pedro = new PedroDrive(follower, Constants.foresightConfig);
        intake = new IntakeSystem(hardwareMap);
        DcMotor m = hardwareMap.get(DcMotor.class, TeleOpConfig.INTAKE);
        intakeMotor = m instanceof DcMotorEx ? (DcMotorEx) m : null;
        tracker = new BallTracker(new LimelightBallCamera(hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT)));
        tracker.camera.start(); // start now so INIT shows whether the pipeline sees pollen
    }

    @Override
    public void init_loop() {
        LimelightBallCamera.Frame f = tracker.camera.poll();
        Pose p = startPose();
        telemetry.addData("Alliance", RobotConfig.Tuning.ALLIANCE);
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg (%s)", p.x(), p.y(), Math.toDegrees(p.heading()), poseSource);
        telemetry.addData("Target piece / pipeline", "%s / %d", TARGET_PIECE, pipeline());
        telemetry.addData("Limelight", tracker.camera.status);
        if (f.fresh) for (int i = 0; i < Math.min(3, f.blobs.size()); i++)
            telemetry.addData("blob " + i, "tx %.1f ty %.1f area %.2f", f.blobs.get(i).tx, f.blobs.get(i).ty, f.blobs.get(i).area);
        telemetry.addData("Intake current", intakeMotor != null ? "available" : "NOT a DcMotorEx: timer-only possession");
        telemetry.addData("Scoring pose", Double.isFinite(BLUE_SCORE_X) && Double.isFinite(BLUE_SCORE_Y) ? "set" : "NOT SET: will aim from wherever it stops");
        telemetry.addLine("Camera geometry is placeholder until CAMERA_* constants are calibrated (BallTrackingVisionTest).");
        telemetry.update();
    }

    @Override
    public void start() {
        RobotConfig.latchMatch();
        follower.setPose(startPose());
        hive = new HiveTargetTracker();
        startNs = System.nanoTime();
        samplePose();
        enter(State.SWEEP, "initial sweep");
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = lastLoopNs == 0 ? 0 : (now - lastLoopNs) * 1e-9;
        lastLoopNs = now;
        samplePose();
        tracker.update(raw);
        double t = (now - startNs) * 1e-9;

        if (t >= AUTO_LENGTH_S && state != State.DONE) enter(State.DONE, "auto time up");
        else if (t >= COLLECT_TIMEOUT_S && collecting()) enter(State.SCORE_DRIVE, "collect timeout");

        lastAmps = Double.NaN;
        if (USE_CURRENT && intakeMotor != null && intakeOn) lastAmps = intakeMotor.getCurrent(CurrentUnit.AMPS);

        DrivePowers cmd = DrivePowers.zero();
        if (raw == null || !raw.finite()) {
            note = "pose not finite: holding still";
        } else {
            cmd = step(now, dt);
        }
        follower.manual(cmd);

        intakeOn = state == State.CONFIRM || (state == State.APPROACH && intakeRequested) || t < seatUntilS;
        if (intakeOn) intake.setPower(INTAKE_POWER);
        else intake.halt();

        telemetry(t);
    }

    @Override
    public void stop() {
        if (intake != null) intake.halt();
        if (pedro != null) pedro.stop();
        if (follower != null) PoseStorage.save(follower.pose()); // TeleOp handoff
        if (tracker != null) tracker.camera.close();
    }

    // ============================== state machine ==============================

    private DrivePowers step(long now, double dt) {
        double rx = raw.p.x, ry = raw.p.y, stateS = (now - stateStartNs) * 1e-9;
        TargetMemory memory = tracker.memory;
        switch (state) {
            case SWEEP: {
                sweepTurned += Math.abs(Vec.wrap(raw.h - sweepLastHeading));
                sweepLastHeading = raw.h;
                if (sweepTurned >= Math.toRadians(SWEEP_DEGREES) || stateS >= SWEEP_TIMEOUT_S) {
                    enter(State.SELECT, String.format(Locale.US, "swept %.0f deg, %d in memory", Math.toDegrees(sweepTurned), memory.targets().size()));
                    return DrivePowers.zero();
                }
                return new DrivePowers(0, 0, SWEEP_TURN_POWER);
            }
            case SELECT: {
                if (count >= CAPACITY) {
                    enter(State.SCORE_DRIVE, "full (" + count + ")");
                    return DrivePowers.zero();
                }
                TargetMemory.Target best = memory.best(tg -> {
                    ApproachPlanner.Plan p = ApproachPlanner.plan(tg.x, tg.y, rx, ry);
                    return p.reachable ? p.cost : Double.NaN;
                });
                if (best == null) {
                    if (resweeps < MAX_RESWEEPS) {
                        resweeps++;
                        enter(State.SWEEP, "no reachable targets: re-sweep " + resweeps);
                    } else enter(State.SCORE_DRIVE, "no targets left");
                    return DrivePowers.zero();
                }
                active = best;
                active.attempts++;
                plan = ApproachPlanner.plan(active.x, active.y, rx, ry);
                dirFrozen = false;
                possession.reset();
                enter(State.ALIGN, String.format(Locale.US, "target #%d at (%.0f, %.0f)%s", active.id, active.x, active.y, plan.staged() ? " wall: staged" : ""));
                return DrivePowers.zero();
            }
            case ALIGN: {
                if (lost(rx, ry)) return DrivePowers.zero();
                if (!dirFrozen) plan = ApproachPlanner.plan(active.x, active.y, rx, ry);
                double turn = turnTo(plan.heading);
                if (Math.abs(lastHeadingErr) < Math.toRadians(ALIGN_TOL_DEG))
                    enter(plan.staged() ? State.STAGE : State.APPROACH, "aligned");
                else if (stateS > APPROACH_TIMEOUT_S) enter(State.SELECT, "align timeout");
                return new DrivePowers(0, 0, turn);
            }
            case STAGE: {
                if (lost(rx, ry)) return DrivePowers.zero();
                plan = ApproachPlanner.plan(active.x, active.y, rx, ry);
                if (!plan.staged()) { // ball got bumped away from the wall
                    enter(State.APPROACH, "no longer a wall ball");
                    return DrivePowers.zero();
                }
                if (Math.hypot(plan.stageX - rx, plan.stageY - ry) < POSITION_TOL_IN) {
                    dirFrozen = true; // the staged direction is final
                    enter(State.APPROACH, "staged");
                } else if (stateS > APPROACH_TIMEOUT_S) enter(State.SELECT, "stage timeout");
                return driveTo(plan.stageX, plan.stageY, plan.heading, DRIVE_MAX_POWER);
            }
            case APPROACH: {
                if (lost(rx, ry)) return DrivePowers.zero();
                updateCapture(rx, ry);
                double remaining = Math.hypot(captureX - rx, captureY - ry);
                if (remaining < INTAKE_ON_DISTANCE_IN) intakeRequested = true; // loop() turns the motor on
                if (intakeOn && possession.update(lastAmps, dt)) {
                    collected("current spike on the way in");
                    return DrivePowers.zero();
                }
                if (remaining < POSITION_TOL_IN) {
                    possession.atBall();
                    enter(State.CONFIRM, "mouth at ball");
                } else if (stateS > APPROACH_TIMEOUT_S) {
                    enter(State.SELECT, "approach timeout");
                    return DrivePowers.zero();
                }
                return driveTo(captureX, captureY, plan.heading, APPROACH_MAX_POWER);
            }
            case CONFIRM: {
                if (possession.update(lastAmps, dt)) {
                    collected(possession.reason() == PossessionDetector.Reason.CURRENT ? "current spike" : "timer (lenient)");
                    return DrivePowers.zero();
                }
                double[] creep = ApproachPlanner.capture(active.x + plan.dirX * CONFIRM_CREEP_IN, active.y + plan.dirY * CONFIRM_CREEP_IN, plan.dirX, plan.dirY);
                return driveTo(creep[0], creep[1], plan.heading, DRIVE_MIN_POWER);
            }
            case SCORE_DRIVE: {
                double h = launcherHeading(now);
                double[] goal = scorePose();
                if (goal == null || Math.hypot(goal[0] - rx, goal[1] - ry) < POSITION_TOL_IN) {
                    enter(State.SCORE_AIM, goal == null ? "no scoring pose set: aim here" : "at scoring pose");
                    return new DrivePowers(0, 0, turnTo(h));
                }
                return driveTo(goal[0], goal[1], h, DRIVE_MAX_POWER);
            }
            case SCORE_AIM: {
                double turn = turnTo(launcherHeading(now));
                scoreSettledS = Math.abs(lastHeadingErr) < Math.toRadians(SCORE_HEADING_TOL_DEG) ? scoreSettledS + dt : 0;
                if (scoreSettledS >= SCORE_SETTLE_S) enter(State.DONE, "aimed at Hive (launcher not fired: drive + aim only)");
                return new DrivePowers(0, 0, turn);
            }
            case DONE:
            default:
                return DrivePowers.zero();
        }
    }

    private boolean collecting() {
        return state != State.SCORE_DRIVE && state != State.SCORE_AIM && state != State.DONE;
    }

    private void enter(State next, String why) {
        state = next;
        stateStartNs = System.nanoTime();
        note = why;
        coarse.reset();
        if (next != State.APPROACH && next != State.CONFIRM) intakeRequested = false;
        if (next == State.SWEEP) {
            sweepTurned = 0;
            sweepLastHeading = raw != null ? raw.h : 0;
        }
        if (next == State.SCORE_AIM) scoreSettledS = 0;
    }

    private void collected(String how) {
        count++;
        tracker.memory.remove(active);
        active = null;
        seatUntilS = (System.nanoTime() - startNs) * 1e-9 + INTAKE_SEAT_S;
        enter(count >= CAPACITY ? State.SCORE_DRIVE : State.SELECT, "got ball " + count + " (" + how + ")");
    }

    /** Drops the target if memory forgot it while we're still far away (close up, the intake may hide it). */
    private boolean lost(double rx, double ry) {
        if (active == null) {
            enter(State.SELECT, "no active target");
            return true;
        }
        if (!tracker.memory.contains(active) && Math.hypot(active.x - rx, active.y - ry) > INTAKE_REACH_IN + INTAKE_ON_DISTANCE_IN) {
            enter(State.SELECT, "target #" + active.id + " vanished");
            active = null;
            return true;
        }
        return false;
    }

    /** Capture point follows the (memory-refined) ball; direction stops following the robot once close. */
    private void updateCapture(double rx, double ry) {
        if (!dirFrozen) {
            plan = ApproachPlanner.plan(active.x, active.y, rx, ry);
            if (Math.hypot(plan.captureX - rx, plan.captureY - ry) < FREEZE_DIRECTION_IN) dirFrozen = true;
        }
        double[] c = ApproachPlanner.capture(active.x, active.y, plan.dirX, plan.dirY);
        captureX = c[0];
        captureY = c[1];
    }

    // ============================== motion helpers ==============================

    /** Turn power toward a Pedro heading (positive = CCW), also storing the error. */
    private double turnTo(double heading) {
        double err = Vec.wrap(heading - raw.h);
        lastHeadingErr = err;
        Double big = coarse.update(err, raw.omega);
        double turn = big != null ? big : HeadingLock.turn(follower, Constants.foresightConfig, heading, TURN_STRENGTH);
        return Double.isFinite(turn) ? Vec.clamp(turn, -MAX_TURN_POWER, MAX_TURN_POWER) : 0;
    }

    /** Field-point P controller (mecanum, any heading) + heading hold. Translation fades out with heading error. */
    private DrivePowers driveTo(double x, double y, double heading, double maxPower) {
        double turn = turnTo(heading);
        double dx = x - raw.p.x, dy = y - raw.p.y, d = Math.hypot(dx, dy);
        if (!Double.isFinite(d) || d < POSITION_TOL_IN / 2) return new DrivePowers(0, 0, turn);
        double power = Vec.clamp(DRIVE_KP * d, DRIVE_MIN_POWER, Math.max(DRIVE_MIN_POWER, maxPower)) * headingFade(lastHeadingErr);
        Vec robot = new Vec(dx / d, dy / d, 0).yaw(-raw.h).mul(power); // field -> robot frame (forward, left)
        double l1 = Math.abs(robot.x) + Math.abs(robot.y), scale = l1 > 0 ? Math.min(1, (1 - Math.abs(turn)) / l1) : 1;
        return new DrivePowers(robot.x * scale, robot.y * scale, turn);
    }

    static double headingFade(double errRad) {
        double e = Math.abs(Math.toDegrees(errRad));
        if (!Double.isFinite(e)) return 0;
        if (e <= ALIGN_TOL_DEG) return 1;
        if (e >= HEADING_FADE_DEG || HEADING_FADE_DEG <= ALIGN_TOL_DEG) return 0;
        return 1 - (e - ALIGN_TOL_DEG) / (HEADING_FADE_DEG - ALIGN_TOL_DEG);
    }

    /** Launcher heading from aimv3's ShotPipeline (aim only), else straight at the nominal Hive cell. */
    private double launcherHeading(long now) {
        aimIn.state = raw;
        aimIn.raw = raw;
        aimIn.sampledAt = sampledAt;
        aimIn.tracker = hive;
        aimIn.armed = true;
        aimIn.aimOnly = true;
        aimIn.poseConfirmed = true;
        Double h = null;
        try {
            h = shotPipeline.update(aimIn, now).heading();
        } catch (RuntimeException ignored) {
        }
        if (h != null && Double.isFinite(h)) return h;
        Vec c = HiveGeometry.nominal(HiveGeometry.startingSign()).center;
        return Vec.wrap(Math.atan2(c.y - raw.p.y, c.x - raw.p.x) - RobotConfig.SHOOTER_YAW);
    }

    private double[] scorePose() {
        if (!Double.isFinite(BLUE_SCORE_X) || !Double.isFinite(BLUE_SCORE_Y)) return null;
        if (RobotConfig.alliance() == RobotConfig.Alliance.RED) {
            double c = FIELD_SIZE_IN / 2;
            return new double[]{2 * c - BLUE_SCORE_X, 2 * c - BLUE_SCORE_Y};
        }
        return new double[]{BLUE_SCORE_X, BLUE_SCORE_Y};
    }

    private Pose startPose() {
        if (Double.isFinite(START_X) && Double.isFinite(START_Y) && Double.isFinite(START_HEADING_DEG)) {
            poseSource = "TrackingConstants START_*";
            return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        }
        boolean red = RobotConfig.Tuning.ALLIANCE == RobotConfig.Alliance.RED;
        double[] p = TeleOpConfig.allianceStart(red);
        poseSource = (red ? "RED" : "BLUE") + " Auto start (TeleOpConfig)";
        return new Pose(p[0], p[1], p[2]);
    }

    private void samplePose() {
        pedro.update();
        sampledAt = System.nanoTime();
        raw = pedro.state();
        tracker.addPose(sampledAt, raw);
    }

    // ============================== telemetry ==============================

    private void telemetry(double t) {
        telemetry.addData("State", "%s  (%s)", state, note);
        telemetry.addData("Time", "%.1f s", t);
        telemetry.addData("Balls", "%d / %d", count, CAPACITY);
        if (raw != null)
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", raw.p.x, raw.p.y, Math.toDegrees(raw.h));
        telemetry.addData("Limelight", tracker.camera.status);
        LimelightBallCamera.Frame f = tracker.lastFrame;
        boolean tv = f != null && !f.blobs.isEmpty();
        telemetry.addData("tv", tv ? 1 : 0);
        if (tv) {
            LimelightBallCamera.Blob b = f.blobs.get(0);
            telemetry.addData("tx / ty / ta", "%.1f / %.1f / %.2f", b.tx, b.ty, b.area);
            double[] p = tracker.lastProjected.isEmpty() ? null : tracker.lastProjected.get(0);
            telemetry.addData("projected (X, Y)", p == null ? "above horizon / out of range" : String.format(Locale.US, "%.1f, %.1f (%.0f in)", p[0], p[1], p[2]));
        }
        telemetry.addData("Latency compensated", tracker.latencyCompensated);
        if (active != null && plan != null) {
            telemetry.addData("Active target", "#%d (%.1f, %.1f) try %d", active.id, active.x, active.y, active.attempts);
            telemetry.addData("Capture point", "%.1f, %.1f  heading %.0f deg", captureX, captureY, Math.toDegrees(plan.heading));
        }
        telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(lastHeadingErr));
        telemetry.addData("Intake", "%s  amps %.2f  baseline %.2f  %s", intakeOn ? "ON" : "off", lastAmps, possession.baseline(), possession.reason());
        int shown = 0;
        for (TargetMemory.Target tg : tracker.memory.targets()) {
            if (shown++ >= TELEMETRY_TARGETS) break;
            telemetry.addData("mem #" + tg.id, "(%.1f, %.1f) hits %d%s", tg.x, tg.y, tg.hits, tg.trusted() ? "" : " (unconfirmed)");
        }
        telemetry.update();
    }
}
