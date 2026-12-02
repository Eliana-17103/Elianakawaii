package org.firstinspires.ftc.teamcode.aimv3;

import com.qualcomm.hardware.limelightvision.*;

import org.firstinspires.ftc.robotcore.external.navigation.*;

import java.util.*;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Relative individual tags. Survey tag->opening offsets in field axes; no MegaTag fixed-map localization.
 */
public final class LimelightHiveVision implements VisionSource {
    public String diagnostics = "no frame";
    private final Limelight3A limelight;
    private double lastTimestamp = Double.NEGATIVE_INFINITY;

    public LimelightHiveVision(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void start() {
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(LL_PIPELINE);
        limelight.start();
    }

    public void close() {
        limelight.stop();
    }

    public List<Observation> poll() {
        List<Observation> observations = new ArrayList<>();
        LLResult latestResult = limelight.getLatestResult();
        if (latestResult == null || !latestResult.isValid() || latestResult.getPipelineIndex() != LL_PIPELINE) return observations;
        long stalenessMs = latestResult.getStaleness();
        double timestampSec = latestResult.getTimestamp();
        if (stalenessMs < 0 || stalenessMs > LL_MAX_STALE_MS || !Double.isFinite(timestampSec) || timestampSec <= lastTimestamp)
            return observations;
        lastTimestamp = timestampSec;
        // Staleness is since Control Hub receipt; subtract camera capture+pipeline processing as an approximation.
        double totalLatencyMs = stalenessMs + latestResult.getCaptureLatency() + latestResult.getTargetingLatency();
        if (!Double.isFinite(totalLatencyMs) || totalLatencyMs < 0 || totalLatencyMs > MAX_VISION_AGE * 1000) return observations;
        long captureTimestampNs = System.nanoTime() - (long) (totalLatencyMs * 1e6);
        StringBuilder diagnostic = new StringBuilder();
        for (LLResultTypes.FiducialResult fiducial : latestResult.getFiducialResults()) {
            int fiducialId = fiducial.getFiducialId();
            if (fiducialId < 30 || fiducialId > 45 || (alliance() == Alliance.RED) != (fiducialId < 38)) continue;
            Vec offset = LL_TAG_TO_OPENING[fiducialId - 30];
            Pose3D pose3d = fiducial.getTargetPoseCameraSpace();
            if (pose3d == null) continue;
            Position cameraPosition = pose3d.getPosition().toUnit(DistanceUnit.INCH);
            // LL optical: right/down/forward. Check FTC adapter axes on hardware before CAMERA_VERIFIED.
            Vec cameraFrameVec = new Vec(cameraPosition.z, -cameraPosition.x, -cameraPosition.y);
            if (!cameraFrameVec.finite() || cameraFrameVec.x <= 0 || cameraFrameVec.norm() > CAMERA_MAX_RANGE) continue;
            Vec robotFrameVec = VisionSource.cameraToRobot(cameraFrameVec);
            diagnostic.append(String.format(Locale.US, "%d: %.1f/%.1f/%.1f; ", fiducialId, robotFrameVec.x, robotFrameVec.y, robotFrameVec.z));
            if (offset == null || !offset.finite() || !Double.isFinite(LL_UP_TAG_Z_MIN) || !Double.isFinite(LL_UP_TAG_Z_MAX) || LL_UP_TAG_Z_MIN >= LL_UP_TAG_Z_MAX)
                continue;
            // Outside the surveyed UP band is not proof of DOWN.
            Orientation orientation = robotFrameVec.z >= LL_UP_TAG_Z_MIN && robotFrameVec.z <= LL_UP_TAG_Z_MAX ? Orientation.UP : Orientation.UNKNOWN;
            boolean audience = (fiducialId >= 34 && fiducialId <= 41);
            observations.add(new Observation(HiveGeometry.cellSign(audience), orientation, robotFrameVec, offset, captureTimestampNs, LL_SIGMA_BASE + LL_SIGMA_RANGE * cameraFrameVec.norm() * cameraFrameVec.norm()));
        }
        diagnostics = diagnostic.toString();
        return observations;
    }
}
