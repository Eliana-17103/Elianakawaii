package org.firstinspires.ftc.teamcode.aimv3;

import android.util.Size;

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

    public WebcamHiveVision(HardwareMap hw) {
        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder().setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
        if (Double.isFinite(WEBCAM_FX) && Double.isFinite(WEBCAM_FY) && Double.isFinite(WEBCAM_CX) && Double.isFinite(WEBCAM_CY) && WEBCAM_FX > 0 && WEBCAM_FY > 0)
            builder.setLensIntrinsics(WEBCAM_FX, WEBCAM_FY, WEBCAM_CX, WEBCAM_CY);
        processor = builder.build();
        portal = new VisionPortal.Builder().setCamera(hw.get(WebcamName.class, WEBCAM))
                .setCameraResolution(new Size(WEBCAM_WIDTH, WEBCAM_HEIGHT)).addProcessor(processor).build();
    }

    public void start() {
    } // portal starts streaming when created; close once at OpMode stop

    public void close() {
        portal.close();
    }

    public List<Observation> poll() {
        List<Observation> out = new ArrayList<>();
        List<AprilTagDetection> ds = processor.getFreshDetections();
        if (ds == null) return out;
        for (AprilTagDetection d : ds) {
            if (!(d instanceof AprilTagClusterDetection) || d.ftcPose == null) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.metadata == null || c.metadata.name == null) continue;
            String name = c.metadata.name.toUpperCase(Locale.ROOT);
            if (!name.startsWith(alliance().name())) continue;
            if (!name.contains("AUDIENCE") && !name.contains("SCORING")) continue;
            double roll = Math.abs(d.ftcPose.roll);
            if (!Double.isFinite(roll) || !Double.isFinite(d.ftcPose.range) || d.ftcPose.range > CAMERA_MAX_RANGE)
                continue;
            // Wider margin than official 90 degree boundary; ambiguous treated as not up.
            Orientation up = roll < WEBCAM_UP_ROLL ? Orientation.UP : roll > WEBCAM_DOWN_ROLL ? Orientation.DOWN : Orientation.UNKNOWN;
            Vec point = VisionSource.cameraToRobot(new Vec(d.ftcPose.y, -d.ftcPose.x, d.ftcPose.z));
            // Field inherited in SDK 11; reflection avoids relying on an unverified SDK 12 field declaration.
            // Fail closed, never substitute receipt time if unavailable.
            long capture;
            try {
                capture = d.getClass().getField("frameAcquisitionNanoTime").getLong(d);
            } catch (ReflectiveOperationException e) {
                continue;
            }
            out.add(new Observation(HiveGeometry.cellSign(name.contains("AUDIENCE")), up, point, new Vec(0, 0, 0), capture, WEBCAM_SIGMA_BASE + WEBCAM_SIGMA_RANGE * d.ftcPose.range * d.ftcPose.range));
        }
        return out;
    }
}
