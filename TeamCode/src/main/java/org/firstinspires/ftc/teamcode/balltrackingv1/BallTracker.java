package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.firstinspires.ftc.teamcode.aimv3.PoseHistory;
import org.firstinspires.ftc.teamcode.aimv3.ShotSolver;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Camera + odometry glue: each fresh Limelight frame is projected using the robot pose AT CAPTURE TIME
 * (aimv3 PoseHistory, so turning while looking doesn't smear targets) and fed into the field memory.
 */
public final class BallTracker {
    public final LimelightBallCamera camera;
    public final TargetMemory memory = new TargetMemory();
    private final PoseHistory history = new PoseHistory();
    /** Last fresh frame and its projections {x, y, range} (null entries = blob above horizon / out of range). */
    public LimelightBallCamera.Frame lastFrame;
    public final List<double[]> lastProjected = new ArrayList<>();
    /** True if the last frame used an interpolated capture-time pose (false = fell back to the current pose). */
    public boolean latencyCompensated;

    public BallTracker(LimelightBallCamera camera) {
        this.camera = camera;
    }

    /** Record every odometry sample (call right after follower.update()). */
    public void addPose(long sampledAtNs, ShotSolver.State state) {
        history.add(sampledAtNs, state);
    }

    /**
     * Poll the camera once; on a fresh frame, project blobs and update memory.
     *
     * @return true if a fresh frame was processed
     */
    public boolean update(ShotSolver.State current) {
        LimelightBallCamera.Frame frame = camera.poll();
        if (!frame.fresh) return false;
        lastFrame = frame;
        lastProjected.clear();
        ShotSolver.State at = history.at(frame.captureNs);
        latencyCompensated = at != null;
        if (at == null) at = current;
        if (at == null || !at.finite()) return true;
        final double rx = at.p.x, ry = at.p.y, rh = at.h;
        List<double[]> points = new ArrayList<>();
        for (LimelightBallCamera.Blob b : frame.blobs) {
            double[] p = BallProjector.project(b.tx, b.ty, rx, ry, rh);
            lastProjected.add(p);
            if (p == null) continue;
            if (Math.hypot(p[0] - rx, p[1] - ry) < SELF_IGNORE_IN) continue; // already under / in the robot
            if (p[0] < 0 || p[0] > FIELD_SIZE_IN || p[1] < 0 || p[1] > FIELD_SIZE_IN) continue; // off-field (walls, people)
            points.add(p);
        }
        memory.update(points, (x, y) -> Math.hypot(x - rx, y - ry) >= SELF_IGNORE_IN && BallProjector.shouldSee(x, y, rx, ry, rh), frame.dtS);
        return true;
    }
}
