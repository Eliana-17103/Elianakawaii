package org.firstinspires.ftc.teamcode.aimv3;
import java.util.List;
/** Each poll returns new observations only. No observation is an absolute robot pose. */
public interface VisionSource extends AutoCloseable {
    enum Orientation {
        UP,
        DOWN,
        UNKNOWN
    }
    final class Observation {
        public final int sign;
        public final boolean up;
        public final Orientation orientation;
        public final Vec robotPoint, worldOffset;
        public final long captureNs;
        public final double sigma;
        public Observation(int sign, boolean up, Vec robotPoint, Vec worldOffset, long captureNs, double sigma) {
            this(sign, up ? Orientation.UP : Orientation.DOWN, robotPoint, worldOffset, captureNs, sigma);
        }
        public Observation(int sign, Orientation orientation, Vec robotPoint, Vec worldOffset, long captureNs, double sigma) {
            this.sign = sign;
            this.orientation = orientation;
            this.up = orientation == Orientation.UP;
            this.robotPoint = robotPoint;
            this.worldOffset = worldOffset;
            this.captureNs = captureNs;
            this.sigma = sigma;
        }
    }
    void start();
    List < Observation > poll();
    void close();
    static Vec cameraToRobot(Vec forwardLeftUp) {
        return forwardLeftUp.pitch(RobotConfig.CAMERA_PITCH).yaw(RobotConfig.CAMERA_YAW).add(RobotConfig.CAMERA_OFFSET);
    }
}