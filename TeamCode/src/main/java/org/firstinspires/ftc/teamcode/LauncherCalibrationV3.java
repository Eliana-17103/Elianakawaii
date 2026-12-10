package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.aimv3.*;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Bench calibration only: no drivetrain commands. Measure distance and TOF externally.
 * Also measures spin-up, per-shot RPM dip/recovery and achieved feed/volley timing for PRECISION and RAPID.
 */
@TeleOp(name = "Launcher Calibration V3", group = "Tuning")
public final class LauncherCalibrationV3 extends OpMode {
    private LauncherController launcher;
    private String error;
    private double rpm = MIN_RPM, hood = HOOD_MIN;
    private boolean up, down, left, right, py, pb, prb;
    private boolean volleyTest;
    private Calibration.Ball ball = Calibration.Ball.POLLEN;
    private FireMode fire = FireMode.PRECISION;
    private long lastLoop, lastVoltage;
    private double loopEma, voltage = Double.NaN;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry); // Panels (graphable) + Driver Hub
        try {
            launcher = new LauncherController(hardwareMap);
        } catch (RuntimeException e) {
            error = e.getMessage();
        }
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        if (lastLoop != 0) {
            double ms = (now - lastLoop) * 1e-6;
            loopEma = loopEma == 0 ? ms : loopEma + .1 * (ms - loopEma);
        }
        lastLoop = now;
        if (launcher == null) {
            telemetry.addData("launcher ERROR", error);
            telemetry.update();
            return;
        }
        if (!gamepad1.x && gamepad1.right_trigger <= .5) { // change settings only with motor disarmed and RT released
            double step = gamepad1.left_bumper ? CAL_RPM_FINE_STEP : CAL_RPM_STEP;
            if (gamepad1.dpad_up && !up) rpm += step;
            if (gamepad1.dpad_down && !down) rpm -= step;
            if (gamepad1.dpad_right && !right) hood += CAL_HOOD_STEP;
            if (gamepad1.dpad_left && !left) hood -= CAL_HOOD_STEP;
            if (gamepad1.y && !py) volleyTest = !volleyTest;
            if (gamepad1.b && !pb)
                ball = ball == Calibration.Ball.POLLEN ? Calibration.Ball.NECTAR : Calibration.Ball.POLLEN;
            if (gamepad1.right_bumper && !prb)
                fire = fire == FireMode.PRECISION ? FireMode.RAPID : FireMode.PRECISION;
        }
        rpm = Vec.clamp(rpm, MIN_RPM, MAX_RPM);
        hood = HOOD_FIXED_HARDWARE ? FIXED_HOOD_DEG : Vec.clamp(hood, HOOD_MIN, HOOD_MAX);
        up = gamepad1.dpad_up;
        down = gamepad1.dpad_down;
        left = gamepad1.dpad_left;
        right = gamepad1.dpad_right;
        py = gamepad1.y;
        pb = gamepad1.b;
        prb = gamepad1.right_bumper;
        int volley = volleyTest ? Math.max(1, Math.min(8, VOLLEY_SIZE)) : 1;
        launcher.setLoopPeriod(loopEma * 1e-3);
        if (VOLTAGE_COMP_F && now - lastVoltage >= 200_000_000L) {
            lastVoltage = now;
            voltage = readVoltage();
            launcher.setBatteryVoltage(voltage);
        }
        launcher.update(LauncherController.setpoint(rpm, hood), gamepad1.x, true, gamepad1.right_trigger > .5, now, volley, FeedProfile.of(ball, fire));
        FeedProfile prof = FeedProfile.of(ball, fire);
        telemetry.addData("RPM set/actual", "%.0f / %.0f", rpm, launcher.measuredRpm());
        // Plain numbers (one per line) so Panels can graph them.
        telemetry.addData("Target RPM", rpm);
        telemetry.addData("Actual RPM", launcher.measuredRpm());
        telemetry.addData("hood degrees", hood);
        telemetry.addData("hardware enabled", SHOOTER_VERIFIED);
        telemetry.addData("ball / fire / volley", ball + " / " + fire + " / " + volley);
        telemetry.addData("launcher", launcher.status());
        telemetry.addData("ready", launcher.ready());
        telemetry.addData("spin-up s", launcher.spinUpS());
        telemetry.addData("last dip rpm / recovery s", "%.0f / %.3f", launcher.lastDipRpm(), launcher.lastRecoveryS());
        telemetry.addData("on / off / volley s", "%.3f / %.3f / %.3f", launcher.lastOnS(), launcher.lastOffS(), launcher.lastVolleyS());
        telemetry.addData("profile minimum volley s", "%.3f", prof.minVolleyS(volley));
        telemetry.addData("loop ms", loopEma);
        telemetry.addLine("Release X+RT to adjust: dpad RPM/hood (LB = fine RPM), Y volley test, B ball, RB fire mode. X spins; RT fires; release RT before the next.");
        telemetry.update();
    }

    private double readVoltage() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double x = s.getVoltage();
            if (x > 0) v = Math.min(v, x);
        }
        return Double.isFinite(v) ? v : Double.NaN;
    }

    @Override
    public void stop() {
        if (launcher != null) launcher.stop();
    }
}
