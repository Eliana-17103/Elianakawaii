package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.firstinspires.ftc.teamcode.aimv3.Vec;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Pure camera geometry (no hardware). Turns Limelight tx/ty into a field (X, Y) by intersecting the pixel ray
 * with the plane z = ball radius (the height of a resting ball's center), and the reverse: where a remembered
 * ball SHOULD appear in the image.
 * <p>
 * Limelight convention: tx + = target RIGHT of crosshair, ty + = target ABOVE crosshair.
 * Assumes a zero-roll mount and a crosshair at the image center (Limelight default).
 */
public final class BallProjector {
    private BallProjector() {
    }

    /**
     * @param robotHeading Pedro heading in radians (launcher direction)
     * @return {fieldX, fieldY, horizontalRangeFromCamera} or null if the ray never reaches the floor / is out of range
     */
    public static double[] project(double txDeg, double tyDeg, double robotX, double robotY, double robotHeading) {
        if (!Double.isFinite(txDeg) || !Double.isFinite(tyDeg) || !Double.isFinite(robotX) || !Double.isFinite(robotY) || !Double.isFinite(robotHeading))
            return null;
        // Ray in the camera frame (forward, left, up), then into the robot frame.
        Vec ray = new Vec(1, -Math.tan(Math.toRadians(txDeg)), Math.tan(Math.toRadians(tyDeg)))
                .pitch(Math.toRadians(CAMERA_PITCH_DEGREES))
                .yaw(Math.toRadians(CAMERA_MOUNT_HEADING_OFFSET));
        double depression = Math.toDegrees(Math.asin(-ray.z / ray.norm()));
        if (!(depression >= MIN_DEPRESSION_DEG)) return null; // at or above the horizon: no floor hit
        double drop = CAMERA_HEIGHT_INCHES - pieceRadius();
        if (!(drop > 0)) return null;
        double t = drop / -ray.z;
        Vec hitRobot = cameraPosition().add(ray.mul(t));
        double range = t * ray.xy();
        if (!(range <= MAX_TRACK_RANGE_IN)) return null;
        Vec world = hitRobot.yaw(robotHeading);
        return new double[]{robotX + world.x, robotY + world.y, range};
    }

    /**
     * Where a field point should appear to the camera.
     *
     * @return {txDeg, tyDeg, horizontalRangeFromCamera}, or null if it is behind the camera
     */
    public static double[] expected(double fieldX, double fieldY, double robotX, double robotY, double robotHeading) {
        Vec robotFrame = new Vec(fieldX - robotX, fieldY - robotY, 0).yaw(-robotHeading);
        Vec fromCamera = new Vec(robotFrame.x, robotFrame.y, pieceRadius()).sub(cameraPosition())
                .yaw(-Math.toRadians(CAMERA_MOUNT_HEADING_OFFSET))
                .pitch(-Math.toRadians(CAMERA_PITCH_DEGREES));
        if (!fromCamera.finite() || fromCamera.x <= 1e-6) return null;
        double tx = Math.toDegrees(Math.atan2(-fromCamera.y, fromCamera.x));
        double ty = Math.toDegrees(Math.atan2(fromCamera.z, fromCamera.x));
        double range = new Vec(robotFrame.x - CAMERA_FORWARD_INCHES, robotFrame.y - CAMERA_LEFT_INCHES, 0).xy();
        return new double[]{tx, ty, range};
    }

    /**
     * True when a ball at this field point should be well inside the camera image and in trusted range.
     */
    public static boolean shouldSee(double fieldX, double fieldY, double robotX, double robotY, double robotHeading) {
        double[] e = expected(fieldX, fieldY, robotX, robotY, robotHeading);
        if (e == null) return false;
        return Math.abs(e[0]) < CAMERA_HFOV_DEG / 2 - FOV_MARGIN_DEG
                && Math.abs(e[1]) < CAMERA_VFOV_DEG / 2 - FOV_MARGIN_DEG
                && e[2] <= MAX_TRACK_RANGE_IN;
    }

    static Vec cameraPosition() {
        return new Vec(CAMERA_FORWARD_INCHES, CAMERA_LEFT_INCHES, CAMERA_HEIGHT_INCHES);
    }
}
