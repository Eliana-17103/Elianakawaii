package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_CX;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_CY;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_FX;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_FY;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_HEIGHT;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.WEBCAM_WIDTH;

/**
 * Captures raw ThriftyCam frames for lens calibration (see
 * https://ftc-docs.firstinspires.org/camera-calibration).
 *
 * Uses the same camera name and resolution as WebcamHiveVision, because intrinsics are only valid
 * for the resolution they were calibrated at.
 *
 * Press X / Square to save a frame. Files go to the Robot Controller's storage root as
 * VisionPortal-ThriftyCal-<session>-NNN.png. The session stamp keeps runs from overwriting each other.
 * Pull them (PowerShell, with the hub plugged in over USB):
 *   adb shell "ls /sdcard/VisionPortal-ThriftyCal-*" | % { adb pull $_.Trim() .\calib\ }
 *
 * Live view on a laptop: join the robot Wi-Fi and open Panels (http://192.168.43.1:8001), Camera Stream widget.
 *
 * An AprilTag processor (same setup as WebcamHiveVision) runs too, so detected tags are outlined in
 * the live view and listed in telemetry. saveNextFrameRaw saves the frame before any overlay is
 * drawn, so the calibration images stay clean.
 */
@TeleOp(name = "Utility: ThriftyCam Frame Capture", group = "Utility")
public class ThriftyCamFrameCapture extends LinearOpMode {

    /** Default physical size (edge of black square, in inches) for tags not in official FTC library. */
    public static double CUSTOM_TAG_SIZE_INCHES = 2.0;

    private static AprilTagLibrary getExtendedTagLibrary() {
        AprilTagLibrary.Builder libBuilder = new AprilTagLibrary.Builder()
                .addTags(AprilTagGameDatabase.getCurrentGameTagLibrary());
        // Add common tag IDs 0..30 with default tag size if not already defined
        for (int id = 0; id <= 30; id++) {
            libBuilder.addTag(id, "Tag " + id, CUSTOM_TAG_SIZE_INCHES, DistanceUnit.INCH);
        }
        return libBuilder.build();
    }

    @Override
    public void runOpMode() {
        AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder()
                .setTagLibrary(getExtendedTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
        boolean calibrated = Double.isFinite(WEBCAM_FX) && Double.isFinite(WEBCAM_FY)
                && Double.isFinite(WEBCAM_CX) && Double.isFinite(WEBCAM_CY) && WEBCAM_FX > 0 && WEBCAM_FY > 0;
        if (calibrated) tagBuilder.setLensIntrinsics(WEBCAM_FX, WEBCAM_FY, WEBCAM_CX, WEBCAM_CY);
        AprilTagProcessor tags = tagBuilder.build();

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM))
                .setCameraResolution(new Size(WEBCAM_WIDTH, WEBCAM_HEIGHT))
                .enableLiveView(true)
                .addProcessor(tags)
                .build();
        PanelsCameraStream.INSTANCE.startStream(portal, 30);

        String session = new SimpleDateFormat("MMdd-HHmmss", Locale.US).format(new Date());
        int frameCount = 0;
        boolean lastX = false;
        long capReqTime = 0;

        try {
            while (!isStopRequested()) {
                boolean x = gamepad1.x;
                boolean streaming = portal.getCameraState() == VisionPortal.CameraState.STREAMING;

                if (x && !lastX && streaming) {
                    portal.saveNextFrameRaw(String.format(Locale.US, "ThriftyCal-%s-%03d", session, frameCount++));
                    capReqTime = System.currentTimeMillis();
                }
                lastX = x;

                telemetry.addLine("### ThriftyCam Frame Capture ###");
                telemetry.addData("Camera", "%s  (%s)", WEBCAM, portal.getCameraState());
                telemetry.addData("Resolution", "%dx%d", WEBCAM_WIDTH, WEBCAM_HEIGHT);
                telemetry.addData("Session", session);
                telemetry.addData("Frames saved", frameCount);
                telemetry.addData("Intrinsics", calibrated ? "RobotConfig" : "NONE (pose/range approximate)");
                telemetry.addData("Custom Tag Size", "%.1f in (black square)", CUSTOM_TAG_SIZE_INCHES);
                List<AprilTagDetection> detections = tags.getDetections();
                telemetry.addData("Tags seen", detections.size());
                for (AprilTagDetection d : detections) {
                    String label;
                    if (d instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                        label = String.format(Locale.US, "Cluster: %s (%d%% found)",
                                c.metadata != null ? c.metadata.name : "Unknown", c.percentClusterFound);
                    } else if (d instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                        label = String.format(Locale.US, "Tag ID %d: %s (margin %.0f)", s.id,
                                s.metadata != null ? s.metadata.name : "Not in library", s.decisionMargin);
                    } else {
                        label = d.getClass().getSimpleName();
                    }

                    telemetry.addLine(label);
                    if (d.ftcPose != null) {
                        telemetry.addLine(String.format(Locale.US,
                                "  DISTANCE: %.1f in (%.2f ft)", d.ftcPose.range, d.ftcPose.range / 12.0));
                        telemetry.addLine(String.format(Locale.US,
                                "  XYZ Offset (in): Forward Y=%.1f, Lateral X=%.1f, Height Z=%.1f",
                                d.ftcPose.y, d.ftcPose.x, d.ftcPose.z));
                        telemetry.addLine(String.format(Locale.US,
                                "  Angles: Bearing=%.1f°, Yaw=%.1f°, Pitch=%.1f°",
                                d.ftcPose.bearing, d.ftcPose.yaw, d.ftcPose.pitch));
                    } else {
                        String centerStr = (d instanceof AprilTagSingleDetection && ((AprilTagSingleDetection) d).center != null)
                                ? String.format(Locale.US, "(%.0f, %.0f) px", ((AprilTagSingleDetection) d).center.x, ((AprilTagSingleDetection) d).center.y)
                                : "unknown";
                        telemetry.addLine(String.format(Locale.US,
                                "  NO DISTANCE/POSE: Center %s (Tag ID missing from library/size)", centerStr));
                    }
                }
                telemetry.addLine(streaming ? "Press X / Square to capture" : "Waiting for camera to stream...");
                if (capReqTime != 0) {
                    if (System.currentTimeMillis() - capReqTime < 1000) telemetry.addLine(">> Captured!");
                    else capReqTime = 0;
                }
                telemetry.addLine("Tip: hold the target still; fill corners & edges; vary tilt.");
                telemetry.update();
                sleep(20);
            }
        } finally {
            PanelsCameraStream.INSTANCE.stopStream();
            portal.close();
        }
    }
}
