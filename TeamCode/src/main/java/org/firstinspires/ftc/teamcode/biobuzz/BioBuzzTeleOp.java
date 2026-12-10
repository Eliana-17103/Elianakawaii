package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * BioBuzz TeleOp: the FieldC TeleOp merged with aimv3 auto-aim and auto-shot.
 * <p>
 * ===================== CONTROLS =====================
 * GAMEPAD 1 (driver: drive + shoot + intake)
 * Left stick ........ drive (field-centric; TeleOpConfig DRIVE_HEADING_OFFSET sets which way is "away")
 * Right stick X ..... turn (ignored while aim is ON)
 * Left bumper ....... SHOOT (hold): auto-shot pulses when aim is ON and auto-shot is available,
 *                     otherwise continuous transfer while the launcher is spinning
 *                     (manual spin: set RobotConfig.Tuning.MANUAL_SPIN = true, speed MANUAL_SPIN_RPM)
 * Right / left trig . intake out / in (negative power = in)
 * Options ........... re-zero field-centric heading (robot's back faces away from you)
 *
 * GAMEPAD 2 (operator)
 * X ................. AIM toggle: turn toward target (disables gamepad 1 rotation while ON)
 * Y ................. switch hive cell
 * A ................. defense arm
 * During INIT: B = switch alliance
 * ====================================================
 */
@TeleOp(name = "BioBuzz TeleOp (aimv3)", group = "TeleOp")
public final class BioBuzzTeleOp extends OpMode {
    // ---- subsystems ----
    private Follower follower;
    private PedroDrive pedro;               // pose/velocity + Pedro update only; it never drives the motors here
    private FieldCentricMecanum drive;
    private IntakeSystem intake;
    private DefenseArm defense;
    private AimAssist aim;
    private LauncherController launcher;
    private String launcherError;
    private Pose handoff; // Auto -> TeleOp pose, or null (then the alliance Auto start is used)
    private VisionSource camera;
    private String cameraStatus = "OFF";
    private HiveTargetTracker tracker;
    private final ShotPipeline pipeline = new ShotPipeline();
    private final ShotPipeline.Inputs aimIn = new ShotPipeline.Inputs();
    private final PoseHistory history = new PoseHistory();
    private final RobotMotion motion = new RobotMotion();
    private ShotLog log;
    // ---- state ----
    private boolean aimOn, poseConfirmed, aimOnly, sotm, requestedSotm;
    private Calibration.Ball ball = Calibration.Ball.POLLEN, requestedBall = ball;
    private FireMode fire = FireMode.PRECISION, requestedFire = fire;
    private Calibration profile;
    private int volley;
    private double manualRpm = MANUAL_START_RPM;
    private String aimNote = "", changeNote = "";
    private ShotSolver.State raw;
    private long sampledAt;
    private List<VisionSource.Observation> pendingCamera = Collections.emptyList();
    private long lastLoop, lastTelemetry, lastVoltage;
    private double loopEma, loopPeak, cachedVoltage = Double.NaN;
    // ---- buttons ----
    private final Edge g2b = new Edge(), g2x = new Edge(), g2y = new Edge(), g2a = new Edge();
    private final Edge g1options = new Edge();

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        if (BULK_CACHING == BulkCaching.AUTO)
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        follower = Constants.create(hardwareMap);
        handoff = PoseStorage.take();
        poseConfirmed = handoff != null || START_VERIFIED;
        // Provisional; start() re-applies the alliance start once the alliance is final (G2 B during INIT).
        follower.setPose(handoff != null ? handoff : allianceStartPose(ALLIANCE));
        pedro = new PedroDrive(follower, Constants.foresightConfig);
        aim = new AimAssist(follower, Constants.foresightConfig);
        // After Constants.create(): FieldC's motor directions must win over Pedro's (MOD2 had this reversed).
        drive = new FieldCentricMecanum(hardwareMap);
        intake = new IntakeSystem(hardwareMap);
        defense = new DefenseArm(hardwareMap);
        buildLauncher(); // always built: manual mode needs it even when auto-shot is off
    }

    /** The alliance's Auto start (TeleOpConfig BLUE_START_*, mirrored for red), as used by BioBuzzAimTest. */
    private static Pose allianceStartPose(Alliance a) {
        double[] p = TeleOpConfig.allianceStart(a != Alliance.BLUE);
        return new Pose(p[0], p[1], p[2]);
    }

    private void buildLauncher() {
        try {
            launcher = new LauncherController(hardwareMap);
            launcherError = null;
        } catch (RuntimeException e) {
            launcher = null;
            launcherError = e.getMessage();
        }
    }

    @Override
    public void init_loop() {
        if (g2b.pressed(gamepad2.b))
            ALLIANCE = ALLIANCE == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        telemetry.addLine("===== ALLIANCE SELECTION =====");
        telemetry.addData("Selected Alliance (G2 B)", ALLIANCE);
        telemetry.addData("Starting cell", START_CELL);
        if (handoff != null)
            telemetry.addData("Start pose", "from Autonomous (%.1f, %.1f, %.0f deg)", handoff.x(), handoff.y(), Math.toDegrees(handoff.heading()));
        else {
            Pose p = allianceStartPose(ALLIANCE);
            telemetry.addData("Start pose", "PLACE ROBOT AT %s Auto start: %.1f, %.1f, %.0f deg", ALLIANCE, p.x(), p.y(), Math.toDegrees(p.heading()));
        }
        telemetry.addData("Pose", "%s", poseConfirmed ? "trusted" : "UNVERIFIED (aim direction may be wrong)");
        telemetry.addData("Launcher", launcherError == null ? (launcher == null ? "not built" : "ok") : "ERROR: " + launcherError);
        telemetry.addData("Auto-shot", autoShotStatus(AIM_ONLY, Calibration.get(DEFAULT_BALL, Calibration.Mode.VELOCITY_ONLY)));
        telemetry.addData("Valid aim / launcher / vision", aimValid() + " / " + launcherValid() + " / " + visionValid());
        telemetry.addLine("Press START when ready");
        telemetry.update();
    }

    @Override
    public void start() {
        latchMatch();
        if (handoff == null) follower.setPose(allianceStartPose(alliance())); // alliance is final now
        aimOnly = AIM_ONLY;
        volley = Math.max(1, Math.min(8, VOLLEY_SIZE));
        fire = requestedFire = DEFAULT_FIRE_MODE == null ? FireMode.PRECISION : DEFAULT_FIRE_MODE;
        sotm = requestedSotm = DEFAULT_SOTM_ENABLED;
        ball = requestedBall = DEFAULT_BALL == null ? Calibration.Ball.POLLEN : DEFAULT_BALL;
        tracker = new HiveTargetTracker();
        if (launcher == null) buildLauncher(); // config may have been fixed in Panels during INIT
        profile = aimOnly ? null : Calibration.get(ball, Calibration.Mode.VELOCITY_ONLY); // fixed hood: VELOCITY_ONLY only
        try {
            if (CAMERA == Camera.WEBCAM) camera = new WebcamHiveVision(hardwareMap);
            else if (CAMERA == Camera.LIMELIGHT)
                camera = new LimelightHiveVision(hardwareMap.get(Limelight3A.class, LIMELIGHT));
            if (camera != null) {
                camera.start();
                cameraStatus = "configured, disabled";
            }
        } catch (RuntimeException e) {
            cameraStatus = "camera failed: " + e.getMessage();
            closeCamera();
        }
        if (LOG_SHOTS) try {
            log = new ShotLog(hardwareMap.appContext.getFilesDir());
        } catch (Exception e) {
            telemetry.addData("log unavailable", e.getMessage());
        }
        samplePose();
        drive.resetHeading(raw.h); // field-centric zero = robot orientation at START (after the pose update, so it matches drive())
        drive.reassertZeroPower(); // Pedro's first idle update set its own zero-power behaviour once
    }

    /**
     * One Pedro update per loop, BEFORE the drive writes (FieldC order). In idle mode Pedro does not drive the motors.
     */
    private void samplePose() {
        pedro.update();
        sampledAt = System.nanoTime();
        raw = pedro.state();
        history.add(sampledAt, raw);
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double loopMs = lastLoop == 0 ? 0 : (now - lastLoop) * 1e-6;
        lastLoop = now;
        loopPeak = Math.max(loopPeak, loopMs);
        if (loopMs > 0) loopEma = loopEma == 0 ? loopMs : loopEma + .1 * (loopMs - loopEma);
        samplePose();
        boolean motionOk = motionValid();
        ShotSolver.State state = motionOk ? motion.update(raw, sampledAt) : raw;
        if (motionOk && sotm && state.finite())
            state = RobotMotion.predict(state, Math.min(MAX_POSE_AGE_S, Math.max(0, (now - sampledAt) * 1e-9)));
        if (!motionOk) motion.reset();

        // ---------- gamepad 2: operator ----------
        if (g2x.pressed(gamepad2.x)) {
            aimOn = !aimOn;
            aim.reset(now);
            pipeline.invalidate();
            aimNote = "";
        }
        if (g2y.pressed(gamepad2.y)) {
            tracker.manualToggle();
            pipeline.invalidate();
        }
        if (g2a.pressed(gamepad2.a)) defense.toggle();
        ingestCamera(now);

        // ---------- gamepad 1: driver ----------
        if (g1options.pressed(gamepad1.options)) drive.resetHeading(raw.h);
        manualRpm = Math.max(MANUAL_MIN_RPM, Math.min(MANUAL_MAX_RPM, MANUAL_SPIN_RPM));
        boolean shootHeld = gamepad1.left_bumper;

        // Queued changes apply only between pulses with the shoot button released.
        if ((launcher == null || !launcher.feeding()) && !shootHeld) applyQueuedChanges(now);
        boolean changePending = ball != requestedBall || sotm != requestedSotm || fire != requestedFire;

        // ---------- aim ----------
        aimIn.state = state;
        aimIn.raw = raw;
        aimIn.sampledAt = sampledAt;
        aimIn.tracker = tracker;
        aimIn.profile = profile;
        aimIn.ball = ball;
        aimIn.armed = aimOn;
        aimIn.sotm = sotm;
        aimIn.aimOnly = aimOnly;
        aimIn.poseConfirmed = poseConfirmed;
        aimIn.changePending = changePending;
        aimIn.searchAllowed = launcher == null || (!launcher.feeding() && !launcher.volleyLatched());
        ShotPipeline.Result r = pipeline.update(aimIn, now);
        Double rotation = null;
        if (aimOn) {
            Double target = r.heading();
            if (target == null)
                aimNote = "no aim heading (" + r.gate + "): gamepad 1 rotation restored";
            else {
                rotation = aim.rotation(target, now);
                if (aim.fault() != null) {
                    aimOn = false;
                    aimNote = aim.fault();
                    rotation = null;
                    pipeline.invalidate();
                } else aimNote = "";
            }
        }
        drive.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, rotation, raw.h);

        // ---------- launcher ----------
        boolean autoShot = aimOn && autoShotStatus(aimOnly, profile).equals("ready") && poseConfirmed && FIELD_VERIFIED;
        int previousPulses = launcher == null ? 0 : launcher.completedPulses();
        boolean wasFeeding = launcher != null && launcher.feeding();
        if (launcher != null) {
            if (VOLTAGE_COMP_F) launcher.setBatteryVoltage(voltage(now));
            launcher.setLoopPeriod(loopEma * 1e-3);
            if (autoShot) launcher.update(r, shootHeld, now, volley, FeedProfile.of(ball, fire));
            else
                launcher.updateManual(manualRpm, MANUAL_SPIN, shootHeld, now);
        }
        // Intake after the launcher so it follows this loop's transfer state: ~50% in while the transfer feeds.
        intake.setPower(IntakeSystem.withTransferAssist(gamepad1.right_trigger - gamepad1.left_trigger,
                launcher != null && launcher.transferRunning()));
        if (log != null && launcher != null && autoShot) {
            boolean completed = launcher.completedPulses() > previousPulses;
            if (completed)
                log.record("pulse_complete", now, raw, r.shot, launcher, tracker, cachedVoltage);
            else if (wasFeeding && !launcher.feeding())
                log.record("pulse_abort", now, raw, r.shot, launcher, tracker, cachedVoltage);
            if (launcher.feeding() && (!wasFeeding || completed))
                log.record("pulse_start", now, raw, r.shot, launcher, tracker, cachedVoltage);
        }
        if (TELEMETRY_HZ <= 0 || now - lastTelemetry >= 1e9 / TELEMETRY_HZ) {
            lastTelemetry = now;
            telemetry(r, autoShot, loopMs, now);
        }
    }

    private String autoShotStatus(boolean aimOnlySetting, Calibration p) {
        return launcher == null ? "no launcher" : aimOnlySetting ? "off (AIM_ONLY)" : p == null ? "off (no calibration profile)" : "ready";
    }

    private void ingestCamera(long now) {
        if (camera == null || !tracker.enabled()) return;
        try {
            // A frame captured after the last pose sample is deferred until history catches up.
            if (!pendingCamera.isEmpty()) {
                tracker.ingest(pendingCamera, history, now);
                pendingCamera = Collections.emptyList();
            }
            List<VisionSource.Observation> observations = camera.poll();
            long newest = 0;
            for (VisionSource.Observation o : observations) newest = Math.max(newest, o.captureNs);
            if (newest > sampledAt) pendingCamera = observations;
            else tracker.ingest(observations, history, now);
        } catch (RuntimeException e) {
            cameraStatus = "poll failed: " + e.getMessage();
            closeCamera();
        }
    }

    private void applyQueuedChanges(long now) {
        if (ball == requestedBall && sotm == requestedSotm && fire == requestedFire) return;
        Calibration next = aimOnly ? null : Calibration.get(requestedBall, Calibration.Mode.VELOCITY_ONLY);
        if (!aimOnly && next == null && requestedBall != ball) {
            changeNote = "no " + requestedBall + " profile; ball change refused";
            requestedBall = ball;
            if (sotm == requestedSotm && fire == requestedFire) return;
        } else changeNote = "";
        boolean ballChange = requestedBall != ball;
        ball = requestedBall;
        sotm = requestedSotm;
        fire = requestedFire;
        if (ballChange && !aimOnly) profile = next;
        if (launcher != null) launcher.resetReadiness(now); // keeps the wheel spinning
        pipeline.invalidate();
    }

    private void closeCamera() {
        pendingCamera = Collections.emptyList();
        if (tracker != null) tracker.setEnabled(false);
        if (camera != null) {
            try {
                camera.close();
            } catch (RuntimeException ignored) {
            }
            camera = null;
        }
    }

    private void telemetry(ShotPipeline.Result r, boolean autoShot, double loopMs, long now) {
        telemetry.addLine("===== AIM =====");
        telemetry.addData("Aim (G2 X)", aimOn ? "ON" : "OFF");
        if (!aimNote.isEmpty()) telemetry.addData("Aim note", aimNote);
        if (aimOn)
            telemetry.addData("Heading error / turn", "%.1f deg / %.2f", Math.toDegrees(aim.lastErrorRad()), aim.lastTurn());
        telemetry.addData("Alliance / cell", alliance() + " / " + tracker.sign() + (tracker.confirmed(now) ? " (confirmed)" : " (CONFIRM: G2 B)"));
        telemetry.addData("Target", r.nominalFallback ? "odometry (vision shot infeasible)" : tracker.status);
        telemetry.addData("Shot gate", r.gate);
        if (r.shot != null)
            telemetry.addData("Distance / RPM / solution", "%.1f in / %.0f / %s", r.shot.distance, r.shot.rpm, r.shot.reason);
        telemetry.addLine("===== LAUNCHER =====");
        telemetry.addData("Mode", autoShot ? "AUTO-SHOT (" + ball + ", " + fire + (sotm ? ", SOTM" : "") + ")" : "MANUAL (spin " + (MANUAL_SPIN ? "ON" : "OFF: set MANUAL_SPIN") + ", LB shoot)");
        if (!changeNote.isEmpty()) telemetry.addData("Change", changeNote);
        telemetry.addData("Auto-shot", autoShotStatus(aimOnly, profile) + (poseConfirmed && FIELD_VERIFIED ? "" : ", pose/field unverified"));
        telemetry.addData("Manual speed (RPM)", "%.0f", manualRpm);
        if (launcher != null) {
            double m = launcher.lastMeasuredRpm(), t = launcher.targetRpm();
            telemetry.addData("Target / actual (RPM)", "%.0f / %.0f", t, m);
            telemetry.addData("Launcher", launcher.status());
            if (autoShot) telemetry.addData("Pulses", launcher.completedPulses() + " / " + volley);
        } else
            telemetry.addData("Launcher", "UNAVAILABLE: " + (launcherError == null ? "not built" : launcherError));
        telemetry.addLine("===== DRIVE =====");
        telemetry.addData("Pedro x / y / heading", "%.1f / %.1f / %.1f deg", raw.p.x, raw.p.y, Math.toDegrees(raw.h));
        telemetry.addData("Pose", "%s", poseConfirmed ? "verified" : "UNVERIFIED");
        telemetry.addData("Field-centric heading", "%.1f deg (%s)", Math.toDegrees(drive.fieldHeading()), drive.headingSource());
        telemetry.addData("Hub IMU heading", "%.1f deg", Math.toDegrees(drive.imuHeading())); // should match if IMU_LOGO / IMU_USB are right
        telemetry.addLine("===== MECHANISMS =====");
        telemetry.addData("Intake", intake.status());
        telemetry.addData("Defense", defense.status());
        telemetry.addData("Vision", cameraStatus);
        telemetry.addData("Loop / avg / peak / solve ms", "%.1f / %.1f / %.1f / %.2f", loopMs, loopEma, loopPeak, r.solveMs);
        telemetry.update();
    }

    /**
     * Hardware voltage read at most 5 Hz.
     */
    private double voltage(long now) {
        if (now - lastVoltage < 200_000_000L && Double.isFinite(cachedVoltage))
            return cachedVoltage;
        lastVoltage = now;
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double x = sensor.getVoltage();
            if (x > 0) v = Math.min(v, x);
        }
        return cachedVoltage = Double.isFinite(v) ? v : Double.NaN;
    }

    @Override
    public void stop() {
        try {
            if (launcher != null) launcher.stop();
        } finally {
            try {
                if (drive != null) drive.halt();
                if (intake != null) intake.halt();
                if (follower != null) follower.stop();
            } finally {
                closeCamera();
                if (log != null) log.close();
            }
        }
    }
}
