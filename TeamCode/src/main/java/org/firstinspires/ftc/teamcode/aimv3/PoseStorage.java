package org.firstinspires.ftc.teamcode.aimv3;

import com.pedropathing.math.Pose;

/**
 * Autonomous should call save(follower.pose()) in stop(). One-time handoff, expires after 60 s.
 */
public final class PoseStorage {
    private static Pose savedPose;
    private static long savedTimestampNs;

    public static void save(Pose pose) {
        savedPose = pose;
        savedTimestampNs = System.nanoTime();
    }

    public static Pose take() {
        Pose retrievedPose = savedPose != null && System.nanoTime() - savedTimestampNs < (long) (RobotConfig.POSE_HANDOFF_S * 1e9) ? savedPose : null;
        savedPose = null;
        return retrievedPose;
    }

    public static void clear() {
        savedPose = null;
    }
}
