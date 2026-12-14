package org.firstinspires.ftc.teamcode.balltrackingv1;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Limelight 3A color-blob pipeline for game pieces (pipeline set by TrackingConstants.TARGET_PIECE).
 * Only returns each camera frame once, and reports fresh frames with ZERO blobs too
 * (the field memory needs "looked and saw nothing" to forget bumped balls).
 */
public final class LimelightBallCamera {
    public static final class Blob {
        public final double tx, ty, area;

        Blob(double tx, double ty, double area) {
            this.tx = tx;
            this.ty = ty;
            this.area = area;
        }
    }

    public static final class Frame {
        static final Frame NONE = new Frame(false, Collections.<Blob>emptyList(), 0, 0);
        /** A new camera frame arrived since the last poll. */
        public final boolean fresh;
        public final List<Blob> blobs;
        /** Estimated capture time, System.nanoTime() base. */
        public final long captureNs;
        /** Seconds since the previous fresh frame. */
        public final double dtS;

        Frame(boolean fresh, List<Blob> blobs, long captureNs, double dtS) {
            this.fresh = fresh;
            this.blobs = blobs;
            this.captureNs = captureNs;
            this.dtS = dtS;
        }
    }

    private final Limelight3A limelight;
    private double lastTimestamp = Double.NEGATIVE_INFINITY;
    private long lastFreshNs;
    private int requestedPipeline = -1;
    public String status = "not started";

    public LimelightBallCamera(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void start() {
        limelight.setPollRateHz(100);
        ensurePipeline();
        limelight.start();
    }

    public void close() {
        limelight.stop();
    }

    private void ensurePipeline() {
        int wanted = pipeline();
        if (wanted != requestedPipeline) {
            limelight.pipelineSwitch(wanted);
            requestedPipeline = wanted;
            lastTimestamp = Double.NEGATIVE_INFINITY;
        }
    }

    public Frame poll() {
        ensurePipeline();
        LLResult r = limelight.getLatestResult();
        if (r == null) {
            status = "no result";
            return Frame.NONE;
        }
        if (r.getPipelineIndex() != requestedPipeline) {
            status = "switching to pipeline " + requestedPipeline + " (on " + r.getPipelineIndex() + ")";
            return Frame.NONE;
        }
        long stale = r.getStaleness();
        double ts = r.getTimestamp();
        if (stale < 0 || stale > LL_MAX_STALE_MS) {
            status = "stale " + stale + " ms";
            return Frame.NONE;
        }
        if (!Double.isFinite(ts) || ts <= lastTimestamp) return Frame.NONE; // same frame as last time
        lastTimestamp = ts;
        long now = System.nanoTime();
        double latencyMs = stale + r.getCaptureLatency() + r.getTargetingLatency();
        if (!Double.isFinite(latencyMs) || latencyMs < 0) latencyMs = stale;
        long captureNs = now - (long) (latencyMs * 1e6);
        double dt = lastFreshNs == 0 ? 0 : (captureNs - lastFreshNs) * 1e-9;
        lastFreshNs = captureNs;

        List<Blob> blobs = new ArrayList<>();
        if (r.isValid()) { // "v" = at least one target
            List<LLResultTypes.ColorResult> colors = r.getColorResults();
            if (colors != null && !colors.isEmpty()) {
                for (LLResultTypes.ColorResult c : colors)
                    add(blobs, c.getTargetXDegrees(), c.getTargetYDegrees(), c.getTargetArea());
            } else {
                add(blobs, r.getTx(), r.getTy(), r.getTa()); // single-target pipelines
            }
        }
        status = String.format("pipeline %d, %d blob(s), %.0f ms latency", requestedPipeline, blobs.size(), latencyMs);
        return new Frame(true, blobs, captureNs, dt);
    }

    private static void add(List<Blob> blobs, double tx, double ty, double area) {
        if (Double.isFinite(tx) && Double.isFinite(ty) && Double.isFinite(area) && area >= MIN_TARGET_AREA)
            blobs.add(new Blob(tx, ty, area));
    }
}
