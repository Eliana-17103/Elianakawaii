package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.biobuzz.AimAssist;
import org.firstinspires.ftc.teamcode.biobuzz.FieldCentricMecanum;
import org.firstinspires.ftc.teamcode.biobuzz.IntakeSystem;
import org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
import static org.firstinspires.ftc.teamcode.autos.AutoConfig.*;

/**
 * One-tip Autonomous, shared by {@link RedOneTipAuto}, {@link BlueOneTipAuto} and their mirrored versions
 * {@link RedMirroredOneTipAuto} / {@link BlueMirroredOneTipAuto}.
 * <p>
 * Routine (Ivy, one command after the other):
 * <ol>
 *   <li>SHOOT: stay at the start and fire the preloaded balls with the calibrated auto-shot. This is exactly the TeleOp
 *       auto-shot path: ShotPipeline (POLLEN PCHIP table: distance to RPM + hood) aims the robot in place with AimAssist,
 *       and LauncherController feeds once RPM, hood and aim are all ready. Ends after the volley, or after
 *       AutoConfig.SHOOT_TIMEOUT_S if a shot never b0 0 t\\\\\\\\\\\   \\\\\\\\ \                                                                                                        j       ecomes ready.</li>
 *   <li>PATH: Pedro follows path1 (start to poi  n ht1, curved, heading linear from the start to the point1 heading).</li>
 *   <li>HOLD point1 until the period ends. stop() hands the pose to TeleOp (PoseStorage).</li>
 * </ol>
 * Target: the CAD starting cell is UP at the start (HiveGeometry.startingSign, START_CELL = CAD_DEFAULT): the RED
 * robot shoots the red half's AUDIENCE-side opening (about 59.3, 55.6), the BLUE robot shoots the blue half's
 * SCORING-side opening (about 84.8, 88.4). Both face their own robot, straight ahead, about 46 in away, inside the 22-71 in table.
 * <p>
 * Poses are written for RED. BLUE is the same routine rotated 180 deg about the field center (72, 72), the same rule
 * TeleOpConfig.allianceStart and HiveGeometry use: (x, y, h) becomes (144 - x, 144 - y, h + 180).
 * <p>
 * MIRRORED: the alliance routine reflected about the field's vertical center line x = 72 (starts on the opposite
 * side of the same wall): (x, y, h) becomes (144 - x, y, 180 - h). The hive target is mirrored the same way
 * (RobotConfig.mirrorHive, HiveGeometry.nominal): the robot shoots the OTHER half's cell on the same audience/scoring
 * side, straight ahead about 46 in away, exactly like the unmirrored routine. The alliance itself does not change.
 * <p>
 * The camera is not used (CAMERA_VERIFIED is false): targeting is odometry-only, so place the robot exactly on the start.
 * AIM_ONLY is ignored here: Autonomous always fires.
 */
public abstract class OneTipAuto extends OpMode {
    // ===================== RED poses (Pedro inches, degrees = launcher heading) =====================
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    // Robot (18 in) flush against the audience wall (y = 9), centred on the red hive half's axis
    // (x = 72 - HIVE_AXIS_OFFSET + HIVE_CENTER_SHIFT = 59.258), launcher facing the hive. Same as TeleOp's red start.
    static final Pose RED_START = poseFactory.of(59.258, 9, 90);
    static final Pose RED_POINT1 = poseFactory.of(12.283, 94.3622, 0);
    static final Pose RED_POINT1_CONTROL1 = poseFactory.of(16.3329, 38.6287, 0);

    /**
     * Pedro field center. The field is rotationally symmetric about it.
     */
    static final double FIELD_CENTER = 72;

    /**
     * RED pose to this alliance: unchanged for RED, rotated 180 deg about the field center for BLUE.
     */
    static Pose forAlliance(Pose red, Alliance alliance) {
        if (alliance == Alliance.RED) return red;
        return new Pose(2 * FIELD_CENTER - red.x(), 2 * FIELD_CENTER - red.y(), Vec.wrap(red.heading() + Math.PI));
    }

    /**
     * Reflect a pose about the vertical center line x = 72 (heading mirrored: h becomes 180 - h).
     */
    static Pose mirror(Pose p) {
        return new Pose(2 * FIELD_CENTER - p.x(), p.y(), Vec.wrap(Math.PI - p.heading()));
    }

    // ===================== alliance poses + path =====================
    private final Alliance alliance;
    private final boolean mirrored;
    private final Pose start, point1, point1Control1;
    private Path path1;

    // ---- subsystems ----
    private Follower follower;
    private PedroDrive pedro;
    private FieldCentricMecanum drive; // rotates in place while aiming (same as TeleOp); Pedro drives the path
    private AimAssist aim;
    private IntakeSystem intake;
    private LauncherController launcher;
    private String launcherError;
    private HiveTargetTracker tracker;
    private final ShotPipeline pipeline = new ShotPipeline();
    private final ShotPipeline.Inputs aimIn = new ShotPipeline.Inputs();
    private final RobotMotion motion = new RobotMotion();
    private Calibration profile;
    private Calibration.Ball ball = Calibration.Ball.POLLEN;
    private FireMode fire = FireMode.PRECISION;

    // ---- per-loop state ----
    private ShotSolver.State raw, state;
    private long sampledAt, lastLoop, startedAt;
    private double loopEma;
    private ShotPipeline.Result lastResult;

    // ---- shoot command state ----
    private long shootStart, lastShootStep;
    private double feedS;
    private boolean shootDone, aimFaulted;
    private String shootResult = "not started", phase = "INIT";

    protected OneTipAuto(Alliance alliance) {
        this(alliance, false);
    }

    /**
     * @param mirrored reflect the alliance routine about x = 72 (start on the opposite side)
     */
    protected OneTipAuto(Alliance alliance, boolean mirrored) {
        this.alliance = alliance;
        this.mirrored = mirrored;
        Pose s = forAlliance(RED_START, alliance), p1 = forAlliance(RED_POINT1, alliance),
                c1 = forAlliance(RED_POINT1_CONTROL1, alliance);
        start = mirrored ? mirror(s) : s;
        point1 = mirrored ? mirror(p1) : p1;
        point1Control1 = mirrored ? mirror(c1) : c1;
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        Scheduler.reset(); // drop anything left over from a previous OpMode
        ALLIANCE = alliance; // also carries over to TeleOp, so it starts on this alliance
        if (BULK_CACHING == BulkCaching.AUTO)
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        PoseStorage.clear();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        pedro = new PedroDrive(follower, Constants.foresightConfig);
        aim = new AimAssist(follower, Constants.foresightConfig);
        drive = new FieldCentricMecanum(hardwareMap); // after Constants.create(), as in TeleOp (same motor directions)
        intake = new IntakeSystem(hardwareMap);
        try {
            launcher = new LauncherController(hardwareMap);
        } catch (RuntimeException e) {
            launcher = null;
            launcherError = e.getMessage();
        }
        path1 = path1();
    }

    @Override
    public void init_loop() {
        ALLIANCE = alliance; // a Panels edit cannot change this OpMode's alliance
        Calibration c = Calibration.get(DEFAULT_BALL == null ? Calibration.Ball.POLLEN : DEFAULT_BALL, Calibration.Mode.BOTH);
        telemetry.addLine("===== " + alliance + " ONE TIP AUTO" + (mirrored ? " (MIRRORED)" : "") + " =====");
        telemetry.addData("PLACE ROBOT AT", "%.2f, %.2f, %.0f deg (launcher heading)", start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Then", "shoot %d, path to %.1f, %.1f, %.0f deg", SHOT_COUNT, point1.x(), point1.y(), Math.toDegrees(point1.heading()));
        telemetry.addData("Launcher", launcher != null ? "ok" : "ERROR: " + launcherError);
        telemetry.addData("Calibration table", c == null ? "NOT LOADED: " + Calibration.lastError()
                : String.format(Locale.US, "%.0f-%.0f in", c.rpm.minDistance(), c.rpm.maxDistance()));
        telemetry.addData("Aim settings", aimValid() ? "ok" : "INVALID (check RobotConfig.Tuning)");
        telemetry.addData("Feed", CONTINUOUS_FEED ? String.format(Locale.US, "continuous, %.1f s of feeding", SHOOT_FEED_S) : SHOT_COUNT + " timed pulses");
        telemetry.update();
    }

    @Override
    public void start() {
        ALLIANCE = alliance;
        latchMatch(); // before the tracker: the starting cell and hive side come from the latched alliance
        mirrorHive(mirrored); // after latchMatch (which clears it); TeleOp's latchMatch clears it again
        follower.setPose(start);
        intake.setFlower(true); // flower up at START, not INIT, so nothing moves before the match begins
        ball = DEFAULT_BALL == null ? Calibration.Ball.POLLEN : DEFAULT_BALL;
        fire = DEFAULT_FIRE_MODE == null ? FireMode.PRECISION : DEFAULT_FIRE_MODE;
        profile = Calibration.get(ball, Calibration.Mode.BOTH);
        tracker = new HiveTargetTracker();
        tracker.confirmManual(); // no trusted camera: trust the CAD starting cell (same as TeleOp)
        samplePose();
        drive.reassertZeroPower(); // Pedro's first idle update set its own zero-power behaviour once
        startedAt = System.nanoTime();
        Scheduler.schedule(Groups.sequential(
                Commands.instant(() -> phase = "SHOOT"),
                shoot(),
                Commands.instant(() -> phase = "PATH"),
                PedroCommands.follow(follower, path1),
                PedroCommands.hold(follower, point1),
                Commands.instant(() -> phase = "DONE (holding point1)")));
    }

    /**
     * One Pedro update per loop, before any command runs. Idle Pedro does not drive the motors.
     */
    private void samplePose() {
        pedro.update();
        sampledAt = System.nanoTime();
        raw = pedro.state();
        state = motionValid() ? motion.update(raw, sampledAt) : raw;
        if (!motionValid()) motion.reset();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double loopMs = lastLoop == 0 ? 0 : (now - lastLoop) * 1e-6;
        lastLoop = now;
        if (loopMs > 0) loopEma = loopEma == 0 ? loopMs : loopEma + .1 * (loopMs - loopEma);
        samplePose();
        Scheduler.execute();
        telemetry(loopMs);
    }

    // ===================== SHOOT command =====================

    private Command shoot() {
        return new CommandBuilder()
                .setStart(() -> {
                    long now = System.nanoTime();
                    shootStart = lastShootStep = now;
                    feedS = 0;
                    shootDone = aimFaulted = false;
                    shootResult = "spinning up / aiming";
                    aim.reset(now);
                    pipeline.invalidate();
                })
                .setExecute(this::shootStep)
                .setDone(() -> shootDone)
                .setEnd(end -> {
                    if (launcher != null) launcher.stop();
                    drive.halt();
                    intake.halt();
                });
    }

    /**
     * One loop of the TeleOp auto-shot with the shoot button held: aim in place, spin + hood from the table, feed when ready.
     */
    private void shootStep() {
        long now = System.nanoTime();
        double dt = Math.min(.1, (now - lastShootStep) * 1e-9);
        lastShootStep = now;
        int shots = Math.max(1, Math.min(8, SHOT_COUNT));

        aimIn.state = state;
        aimIn.raw = raw;
        aimIn.sampledAt = sampledAt;
        aimIn.tracker = tracker;
        aimIn.profile = profile;
        aimIn.ball = ball;
        aimIn.armed = !aimFaulted;
        aimIn.sotm = false; // stationary shots (USE_TOF is off)
        aimIn.aimOnly = false; // Autonomous always fires
        aimIn.poseConfirmed = true; // known start pose
        aimIn.changePending = false;
        aimIn.searchAllowed = launcher == null || (!launcher.feeding() && !launcher.volleyLatched());
        ShotPipeline.Result r = pipeline.update(aimIn, now);
        lastResult = r;

        Double rotation = null;
        if (!aimFaulted) {
            Double target = r.heading();
            if (target != null) {
                rotation = aim.rotation(target, now);
                if (aim.fault() != null) {
                    aimFaulted = true;
                    rotation = null;
                }
            }
        }
        if (rotation != null) drive.drive(0, 0, 0, rotation);
        else drive.halt();

        if (launcher != null) {
            launcher.setLoopPeriod(loopEma * 1e-3);
            launcher.update(r, true, now, shots, FeedProfile.of(ball, fire));
            if (launcher.feeding()) feedS += dt;
        }
        // ~50% intake while the transfer feeds, so it pushes balls along (TeleOp's transfer assist).
        intake.setPower(IntakeSystem.withTransferAssist(0, launcher != null && launcher.transferRunning()));

        double elapsed = (now - shootStart) * 1e-9;
        boolean fired = launcher != null && (CONTINUOUS_FEED ? feedS >= SHOOT_FEED_S
                : launcher.completedPulses() >= shots && !launcher.feeding());
        if (fired) {
            shootDone = true;
            shootResult = String.format(Locale.US, "fired (%.1f s)", elapsed);
        } else if (launcher == null) {
            shootDone = true;
            shootResult = "SKIPPED: launcher error " + launcherError;
        } else if (profile == null) {
            shootDone = true;
            shootResult = "SKIPPED: no calibration (" + Calibration.lastError() + ")";
        } else if (aimFaulted) {
            shootDone = true;
            shootResult = "SKIPPED: " + aim.fault();
        } else if (elapsed >= SHOOT_TIMEOUT_S) {
            shootDone = true;
            shootResult = String.format(Locale.US, "TIMED OUT after %.1f s (gate: %s, launcher: %s)", elapsed, r.gate, launcher.status());
        }
    }

    // ===================== telemetry / stop =====================

    private void telemetry(double loopMs) {
        double t = (System.nanoTime() - startedAt) * 1e-9;
        telemetry.addData(alliance + " one tip", "%s  (%.1f s)", phase, t);
        telemetry.addData("Shoot", shootResult);
        if ("SHOOT".equals(phase) && lastResult != null) {
            telemetry.addData("Shot gate", lastResult.gate);
            if (lastResult.shot != null)
                telemetry.addData("Distance / RPM / hood", "%.1f in / %.0f / %.3f", lastResult.shot.distance, lastResult.shot.rpm, lastResult.shot.hood);
            telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(aim.lastErrorRad()));
            if (launcher != null) {
                telemetry.addData("Target / actual RPM", "%.0f / %.0f", launcher.targetRpm(), launcher.lastMeasuredRpm());
                telemetry.addData("Launcher", launcher.status());
            }
            telemetry.addData("Fed", CONTINUOUS_FEED ? String.format(Locale.US, "%.2f / %.1f s", feedS, SHOOT_FEED_S)
                    : (launcher == null ? 0 : launcher.completedPulses()) + " / " + SHOT_COUNT + " pulses");
        }
        if ("PATH".equals(phase))
            telemetry.addData("Path completion", "%.0f %%", 100 * follower.parametricCompletion());
        telemetry.addData("Pose x / y / heading", "%.1f / %.1f / %.1f deg", raw.p.x, raw.p.y, Math.toDegrees(raw.h));
        telemetry.addData("Loop / avg ms", "%.1f / %.1f", loopMs, loopEma);
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        try {
            if (follower != null) {
                Pose p = follower.pose();
                if (Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading()))
                    PoseStorage.save(p); // TeleOp picks this up within RobotConfig.POSE_HANDOFF_S
            }
        } finally {
            try {
                if (launcher != null) launcher.stop();
            } finally {
                if (drive != null) drive.halt();
                if (intake != null) intake.halt();
                if (follower != null) follower.stop();
            }
        }
    }
}
