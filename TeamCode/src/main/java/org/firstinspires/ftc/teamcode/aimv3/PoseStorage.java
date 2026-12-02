package org.firstinspires.ftc.teamcode.aimv3;

import com.pedropathing.math.Pose;

/**
 * Autonomous should call save(follower.pose()) in stop(). One-time handoff, expires after 60 s.
 */
public final class PoseStorage {
    private static Pose pose;
    private static long time;

    public static void save(Pose p) {
        pose = p;
        time = System.nanoTime();
    }

    public static Pose take() {
        Pose p = pose != null && System.nanoTime() - time < (long) (RobotConfig.POSE_HANDOFF_S * 1e9) ? pose : null;
        pose = null;
        return p;
    }

    public static void clear() {
        pose = null;
    }
}
