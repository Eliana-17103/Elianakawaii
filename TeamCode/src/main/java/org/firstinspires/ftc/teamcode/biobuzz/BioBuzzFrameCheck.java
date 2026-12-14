package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.aimv3.Vec;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

/**
 * Measures how Pedro's robot frame sits relative to the LAUNCHER. No gamepad, no motors driven.
 * <p>
 * 1. INIT + START from Panels with the robot still.
 * 2. Push the robot by hand, LAUNCHER FIRST, about 1-2 ft in a straight line (don't rotate it).
 * 3. Read "Launcher-first push measured as". The goal is FORWARD (Pedro front = launcher).
 * BACKWARD -> Pedro's front is the launcher's back: rotate the Pedro config 180 deg.
 * LEFT / RIGHT -> Pedro's front is 90 deg off: the pods/drive are rotated 90 deg.
 * "Launcher direction in Pedro's robot frame" gives the exact angle.
 * 4. Rotate the robot counter-clockwise (seen from above): "Rotation" must say CCW (heading increasing).
 * Restart the OpMode to measure again.
 */
@TeleOp(name = "BioBuzz Frame Check (no gamepad)", group = "Test")
public final class BioBuzzFrameCheck extends OpMode {
    private Follower follower;
    private Pose start;

    @Override
    public void init() {
        telemetry = PanelsTelemetryBridge.withPanels(telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72, 72, 0));
    }

    @Override
    public void start() {
        follower.update();
        start = follower.pose();
    }

    @Override
    public void loop() {
        follower.update();
        Pose p = follower.pose();
        double dx = p.x() - start.x(), dy = p.y() - start.y(), dist = Math.hypot(dx, dy);
        double h0 = start.heading();
        // displacement expressed in Pedro's robot frame at the start (x = Pedro forward, y = Pedro left)
        double fwd = dx * Math.cos(h0) + dy * Math.sin(h0), left = -dx * Math.sin(h0) + dy * Math.cos(h0);
        double angleDeg = Math.toDegrees(Math.atan2(left, fwd));
        double turnDeg = Math.toDegrees(Vec.wrap(p.heading() - h0));
        String measured = dist < 6 ? "(push it at least 6 in)" : Math.abs(angleDeg) <= 30 ? "FORWARD (good: Pedro front = launcher)"
                : Math.abs(angleDeg) >= 150 ? "BACKWARD (Pedro front is the launcher's back: 180 deg off)"
                : angleDeg > 0 ? "LEFT (Pedro front is 90 deg off)" : "RIGHT (Pedro front is 90 deg off)";
        telemetry.addData("Launcher-first push measured as", measured);
        telemetry.addData("Launcher direction in Pedro's robot frame", "%.0f deg (0 = Pedro front, 90 = Pedro left)", dist < 6 ? Double.NaN : angleDeg);
        telemetry.addData("Moved / turned", "%.1f in / %.1f deg", dist, turnDeg);
        telemetry.addData("Rotation", Math.abs(turnDeg) < 5 ? "(rotate CCW to check)" : turnDeg > 0 ? "CCW = heading increasing (correct)" : "CW reading: if you turned it CCW, Pedro's heading is mirrored");
        telemetry.addData("Pose x / y / heading", "%.1f / %.1f / %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine("Push launcher-first in a straight line without rotating. Restart to measure again.");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
    }
}
