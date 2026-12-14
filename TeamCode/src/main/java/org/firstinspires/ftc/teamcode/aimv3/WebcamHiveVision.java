package org.firstinspires.ftc.teamcode.aimv3;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.*;

import java.util.*;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * SDK 12 cluster pose is already at the cell opening. Camera must face forward, zero roll.
 */
public final class WebcamHiveVision implements VisionSource {
    private final VisionPortal portal;
    private final AprilTagProcessor processor;

    public WebcamHiveVision(HardwareMap hardwareMap) {
        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder().setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
        if (Double.isFinite(WEBCAM_FX) && Double.isFinite(WEBCAM_FY) && Double.isFinite(WEBCAM_CX) && Double.isFinite(WEBCAM_CY) && WEBCAM_FX > 0 && WEBCAM_FY > 0)
            builder.setLensIntrinsics(WEBCAM_FX, WEBCAM_FY, WEBCAM_CX, WEBCAM_CY);
        processor = builder.build();
        portal = new VisionPortal.Builder().setCamera(hardwareMap.get(WebcamName.class, WEBCAM))
                .setCameraResolution(new Size(WEBCAM_WIDTH, WEBCAM_HEIGHT)).addProcessor(processor).build();
        PanelsCameraStream.INSTANCE.startStream(portal, 15);
    }

    public void start() {
    } // portal starts streaming when created; close once at OpMode stop

    public void close() {
        PanelsCameraStream.INSTANCE.stopStream();
        portal.close();
    }

    public List<Observation> poll() {
        List<Observation> observations = new ArrayList<>();
        List<AprilTagDetection> detections = processor.getFreshDetections();
        if (detections == null) return observations;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.name == null) continue;
            String name = cluster.metadata.name.toUpperCase(Locale.ROOT);
            if (!name.startsWith(alliance().name())) continue;
            if (!name.contains("AUDIENCE") && !name.contains("SCORING")) continue;
            double rollDegrees = Math.abs(detection.ftcPose.roll);
            if (!Double.isFinite(rollDegrees) || !Double.isFinite(detection.ftcPose.range) || detection.ftcPose.range > CAMERA_MAX_RANGE)
                continue;
            // Wider margin than official 90 degree boundary; ambiguous treated as not up.
            Orientation orientation = rollDegrees < WEBCAM_UP_ROLL ? Orientation.UP : rollDegrees > WEBCAM_DOWN_ROLL ? Orientation.DOWN : Orientation.UNKNOWN;
            Vec robotPoint = VisionSource.cameraToRobot(new Vec(detection.ftcPose.y, -detection.ftcPose.x, detection.ftcPose.z));
            // Field inherited in SDK 11; reflection avoids relying on an unverified SDK 12 field declaration.
            // Fail closed, never substitute receipt time if unavailable.
            long frameCaptureNs;
            try {
                frameCaptureNs = detection.getClass().getField("frameAcquisitionNanoTime").getLong(detection);
            } catch (ReflectiveOperationException e) {
                continue;
            }
            observations.add(new Observation(HiveGeometry.cellSign(name.contains("AUDIENCE")), orientation, robotPoint, new Vec(0, 0, 0), frameCaptureNs, WEBCAM_SIGMA_BASE + WEBCAM_SIGMA_RANGE * detection.ftcPose.range * detection.ftcPose.range));
        }
        return observations;
    }
}
