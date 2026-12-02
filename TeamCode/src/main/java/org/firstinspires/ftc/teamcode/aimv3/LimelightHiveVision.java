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
    private final Limelight3A ll;
    private double lastTimestamp = Double.NEGATIVE_INFINITY;

    public LimelightHiveVision(Limelight3A ll) {
        this.ll = ll;
    }

    public void start() {
        ll.setPollRateHz(100);
        ll.pipelineSwitch(LL_PIPELINE);
        ll.start();
    }

    public void close() {
        ll.stop();
    }

    public List<Observation> poll() {
        List<Observation> out = new ArrayList<>();
        LLResult r = ll.getLatestResult();
        if (r == null || !r.isValid() || r.getPipelineIndex() != LL_PIPELINE) return out;
        long stale = r.getStaleness();
        double stamp = r.getTimestamp();
        if (stale < 0 || stale > LL_MAX_STALE_MS || !Double.isFinite(stamp) || stamp <= lastTimestamp)
            return out;
        lastTimestamp = stamp;
        // Staleness is since Control Hub receipt; subtract camera capture+pipeline processing as an approximation.
        double latency = stale + r.getCaptureLatency() + r.getTargetingLatency();
        if (!Double.isFinite(latency) || latency < 0 || latency > MAX_VISION_AGE * 1000) return out;
        long capture = System.nanoTime() - (long) (latency * 1e6);
        StringBuilder diagnostic = new StringBuilder();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id < 30 || id > 45 || (alliance() == Alliance.RED) != (id < 38)) continue;
            Vec offset = LL_TAG_TO_OPENING[id - 30];
            Pose3D p = f.getTargetPoseCameraSpace();
            if (p == null) continue;
            Position xyz = p.getPosition().toUnit(DistanceUnit.INCH);
            // LL optical: right/down/forward. Check FTC adapter axes on hardware before CAMERA_VERIFIED.
            Vec cam = new Vec(xyz.z, -xyz.x, -xyz.y);
            if (!cam.finite() || cam.x <= 0 || cam.norm() > CAMERA_MAX_RANGE) continue;
            Vec robot = VisionSource.cameraToRobot(cam);
            diagnostic.append(String.format(Locale.US, "%d: %.1f/%.1f/%.1f; ", id, robot.x, robot.y, robot.z));
            if (offset == null || !offset.finite() || !Double.isFinite(LL_UP_TAG_Z_MIN) || !Double.isFinite(LL_UP_TAG_Z_MAX) || LL_UP_TAG_Z_MIN >= LL_UP_TAG_Z_MAX)
                continue;
            // Outside the surveyed UP band is not proof of DOWN.
            Orientation up = robot.z >= LL_UP_TAG_Z_MIN && robot.z <= LL_UP_TAG_Z_MAX ? Orientation.UP : Orientation.UNKNOWN;
            boolean audience = (id >= 34 && id <= 41);
            out.add(new Observation(HiveGeometry.cellSign(audience), up, robot, offset, capture, LL_SIGMA_BASE + LL_SIGMA_RANGE * cam.norm() * cam.norm()));
        }
        diagnostics = diagnostic.toString();
        return out;
    }
}
