package org.firstinspires.ftc.teamcode.balltrackingv1;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.aimv3.PedroDrive;
import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;
import org.firstinspires.ftc.teamcode.aimv3.ShotSolver;
import org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * NO MOTORS MOVE. Calibrates and checks the Limelight pollen pipeline + projection.
 * <ol>
 *   <li>Set CAMERA_MOUNT_HEADING_OFFSET / CAMERA_HEIGHT_INCHES / CAMERA_FORWARD/LEFT_INCHES in Panels.</li>
 *   <li>Put ONE ball straight out from the lens on the floor, measure lens-to-ball floor distance, enter it as
 *       CAL_BALL_DISTANCE_IN: telemetry shows the CAMERA_PITCH_DEGREES that makes it exact. Copy it in.</li>
 *   <li>Move the ball around: "robot-relative" should match a tape measure (forward = launcher side, left = +).</li>
 *   <li>Push the robot around by hand: remembered field (X, Y) should stay put (odometry + latency compensation).</li>
 * </ol>
 * The robot pose starts at the field center facing +X (launcher), so field = robot-relative + (72, 72) at START.
 */
@TeleOp(name = "Ball Tracking v1 Vision Test (no motors)", group = "balltrackingv1")
public final class BallTrackingVisionTest extends OpMode {
    private Follower follower;
    private PedroDrive pedro;
    private BallTracker tracker;

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        follower = Constants.create(hardwareMap);
        pedro = new PedroDrive(follower, Constants.foresightConfig);
        tracker = new BallTracker(new LimelightBallCamera(hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT)));
        tracker.camera.start();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(FIELD_SIZE_IN / 2, FIELD_SIZE_IN / 2, 0));
        tracker.memory.clear();
    }

    @Override
    public void init_loop() {
        show(null);
    }

    @Override
    public void loop() {
        pedro.update(); // localization only; this OpMode never commands the drive
        long sampled = System.nanoTime();
        ShotSolver.State s = pedro.state();
        tracker.addPose(sampled, s);
        tracker.update(s);
        show(s);
    }

    private void show(ShotSolver.State s) {
        if (s == null) tracker.update(null); // INIT: poll camera, memory skipped (no pose)
        telemetry.addData("Piece / pipeline", "%s / %d", TARGET_PIECE, pipeline());
        telemetry.addData("Limelight", tracker.camera.status);
        telemetry.addData("Camera", "yaw %.0f, height %.1f, pitch %.1f, at (%.1f fwd, %.1f left)",
                CAMERA_MOUNT_HEADING_OFFSET, CAMERA_HEIGHT_INCHES, CAMERA_PITCH_DEGREES, CAMERA_FORWARD_INCHES, CAMERA_LEFT_INCHES);
        LimelightBallCamera.Frame f = tracker.lastFrame;
        int n = f == null ? 0 : f.blobs.size();
        telemetry.addData("tv / blobs", "%d / %d", n > 0 ? 1 : 0, n);
        for (int i = 0; i < Math.min(n, 4); i++) {
            LimelightBallCamera.Blob b = f.blobs.get(i);
            double[] rel = BallProjector.project(b.tx, b.ty, 0, 0, 0);
            telemetry.addData("blob " + i, "tx %.1f ty %.1f ta %.2f -> %s", b.tx, b.ty, b.area,
                    rel == null ? "above horizon / too far" : String.format(Locale.US, "robot-rel %.1f fwd, %.1f left (range %.1f)", rel[0], rel[1], rel[2]));
            if (i == 0 && Double.isFinite(CAL_BALL_DISTANCE_IN) && CAL_BALL_DISTANCE_IN > 0) {
                double depression = Math.toDegrees(Math.atan2(CAMERA_HEIGHT_INCHES - pieceRadius(), CAL_BALL_DISTANCE_IN));
                telemetry.addData("Pitch that makes blob 0 exact", "%.2f deg (current %.2f)", -depression - b.ty, CAMERA_PITCH_DEGREES);
            }
        }
        if (s != null) {
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", s.p.x, s.p.y, Math.toDegrees(s.h));
            telemetry.addData("Latency compensated", tracker.latencyCompensated);
            int shown = 0;
            for (TargetMemory.Target t : tracker.memory.targets()) {
                if (shown++ >= TELEMETRY_TARGETS) break;
                ApproachPlanner.Plan p = ApproachPlanner.plan(t.x, t.y, s.p.x, s.p.y);
                telemetry.addData("mem #" + t.id, "(%.1f, %.1f) hits %d %s%s, path %.0f in", t.x, t.y, t.hits,
                        t.trusted() ? "trusted" : "unconfirmed", p.staged() ? ", wall-staged" : "", p.cost);
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (tracker != null) tracker.camera.close();
    }
}
