package org.firstinspires.ftc.teamcode.aimv3;
import com.pedropathing.math.Pose;
/** Autonomous should call save(follower.pose()) in stop(). One-time handoff, expires after 60 s. */
public final class PoseStorage {
    private static Pose pose;private static long time;
    public static void save(Pose p){pose=p;time=System.nanoTime();}
    public static Pose take(){Pose p=System.nanoTime()-time<60_000_000_000L?pose:null;pose=null;return p;}
    public static void clear(){pose=null;}
}
