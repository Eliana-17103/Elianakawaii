package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Aim test with NO gamepad: after START (+ AIM_TEST_DELAY_S) the robot rotates in place to face the target cell
 * and keeps facing it until STOP or AIM_TEST_MAX_S. Rotation only: no translation, no launcher, no intake.
 * Same code path as BioBuzzTeleOp's aim (ShotPipeline -> AimAssist -> FieldCentricMecanum).
 * <p>
 * Start it from Panels' OpMode control. Set RobotConfig ALLIANCE (and START_CELL) in Panels. Place the robot at that
 * alliance's Auto start, or set TeleOpConfig AIM_TEST_X / _Y / _HEADING_DEG (launcher heading) to where it really is.
 * Safety: put the robot where it can spin freely; STOP in Panels or the power switch ends it.
 * Turn power is capped at AIM_TEST_MAX_TURN, and a wrong turn direction stops the robot (flip AIM_TURN_SIGN).
 */
@TeleOp(name = "BioBuzz Aim Test (no gamepad)", group = "Test")
public final class BioBuzzAimTest extends OpMode {
    private Follower follower;
    private PedroDrive pedro;
    private FieldCentricMecanum drive;
    private AimAssist aim;
    private HiveTargetTracker tracker;
    private final ShotPipeline pipeline = new ShotPipeline();
    private final ShotPipeline.Inputs aimIn = new ShotPipeline.Inputs();
    private ShotSolver.State raw;
    private long sampledAt, startedAt, settledSince;
    private String poseSource, status = "waiting", fault;
    private boolean done;

    private Pose saved;

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        follower = Constants.create(hardwareMap);
        saved = PoseStorage.take();
        pedro = new PedroDrive(follower, Constants.foresightConfig);
        aim = new AimAssist(follower, Constants.foresightConfig);
        drive = new FieldCentricMecanum(hardwareMap); // after Constants.create(), as in BioBuzzTeleOp
    }

    /**
     * Pose order: AIM_TEST_X/Y/HEADING if all set, else the Auto handoff, else this alliance's Auto start.
     */
    private Pose chooseStartPose() {
        if (Double.isFinite(AIM_TEST_X) && Double.isFinite(AIM_TEST_Y) && Double.isFinite(AIM_TEST_HEADING_DEG)) {
            poseSource = "AIM_TEST_X/Y/HEADING";
            return new Pose(AIM_TEST_X, AIM_TEST_Y, Math.toRadians(AIM_TEST_HEADING_DEG));
        }
        if (saved != null) {
            poseSource = "Auto handoff";
            return saved;
        }
        boolean red = RobotConfig.Tuning.ALLIANCE == RobotConfig.Alliance.RED;
        double[] p = TeleOpConfig.allianceStart(red);
        poseSource = (red ? "RED" : "BLUE") + " Auto start (place the robot there)";
        return new Pose(p[0], p[1], p[2]);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance / start cell", allianceName() + " / " + RobotConfig.Tuning.START_CELL);
        Pose preview = chooseStartPose();
        telemetry.addData("Pose at START", "%.1f, %.1f, %.0f deg", preview.x(), preview.y(), Math.toDegrees(preview.heading()));
        telemetry.addData("Pose source", poseSource);
        telemetry.addData("Aim valid", aimValid());
        telemetry.addLine("START: robot rotates in place toward the target after " + AIM_TEST_DELAY_S + " s");
        telemetry.update();
    }

    private static String allianceName() {
        return String.valueOf(RobotConfig.Tuning.ALLIANCE);
    }

    @Override
    public void start() {
        latchMatch();
        follower.setPose(chooseStartPose());
        tracker = new HiveTargetTracker();
        samplePose();
        drive.reassertZeroPower();
        startedAt = System.nanoTime();
        aim.reset(startedAt);
    }

    private void samplePose() {
        pedro.update();
        sampledAt = System.nanoTime();
        raw = pedro.state();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        samplePose();
        double t = (now - startedAt) * 1e-9;
        Double rotation = null;
        ShotPipeline.Result r = null;
        if (done) {
            status = fault != null ? "STOPPED: " + fault : "done (AIM_TEST_MAX_S reached)";
        } else if (t < AIM_TEST_DELAY_S) {
            status = String.format("starting in %.1f s", AIM_TEST_DELAY_S - t);
        } else if (t > AIM_TEST_MAX_S) {
            done = true;
            status = "done (AIM_TEST_MAX_S reached)";
        } else {
            aimIn.state = raw;
            aimIn.raw = raw;
            aimIn.sampledAt = sampledAt;
            aimIn.tracker = tracker;
            aimIn.armed = true;
            aimIn.aimOnly = true;
            aimIn.poseConfirmed = true; // aim only: no profile, no flywheel
            r = pipeline.update(aimIn, now);
            Double target = r.heading();
            if (target == null) status = "no aim heading: " + r.gate;
            else {
                double rot = aim.rotation(target, now);
                if (aim.fault() != null) {
                    fault = aim.fault();
                    done = true;
                } else {
                    rotation = Math.max(-AIM_TEST_MAX_TURN, Math.min(AIM_TEST_MAX_TURN, rot));
                    boolean onTarget = Math.abs(aim.lastErrorRad()) < Math.toRadians(1);
                    if (!onTarget) settledSince = 0;
                    else if (settledSince == 0) settledSince = now;
                    status = settledSince != 0 && now - settledSince > 500_000_000L ? "AIMED (within 1 deg for 0.5 s)" : "aiming";
                }
            }
        }
        if (rotation != null) drive.drive(0, 0, 0, rotation);
        else drive.halt();
        telemetry.addData("Status", status);
        telemetry.addData("Pose x / y / heading", "%.1f / %.1f / %.1f deg", raw.p.x, raw.p.y, Math.toDegrees(raw.h));
        if (r != null && r.shot != null)
            telemetry.addData("Target heading / distance", "%.1f deg / %.1f in", Math.toDegrees(r.shot.heading), r.shot.distance);
        telemetry.addData("Heading error / turn", "%.1f deg / %.2f", Math.toDegrees(aim.lastErrorRad()), aim.lastTurn());
        telemetry.addData("Turn sign", aim.signProven() ? "confirmed (reached target)" : "not yet confirmed");
        telemetry.addData("Turn mode", aim.coarse() ? "large-error turn (committed direction)" : "heading controller");
        telemetry.addData("Pose source", poseSource);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) drive.halt();
        if (follower != null) follower.stop();
    }
}
