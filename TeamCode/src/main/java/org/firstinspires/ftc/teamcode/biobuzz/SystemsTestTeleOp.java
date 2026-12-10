package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * Minimal launcher / transfer / intake TeleOp, mapped to gamepad1 like BioBuzzTeleOp's manual mode.
 * <p>
 * GAMEPAD 1
 * Left / right trigger ... intake in / out (left trigger = negative power = in)
 * Right bumper ........... launcher spin (hold) at the D-pad speed
 * Left bumper ............ transfer feed (hold)
 * D-pad up / down ........ launcher speed +/- 40 RPM (flywheel motor)
 */
@TeleOp(name = "Mechanism Test (launcher/transfer/intake)", group = "TeleOp")
public final class SystemsTestTeleOp extends OpMode {
    private static final double START_RPM = 2830, MIN_RPM = 0, MAX_RPM = 5360, STEP_RPM = 40;
    /** Encoder ticks per flywheel motor revolution; the hub's velocity control works in ticks per second. */
    private static final double TICKS_PER_REV = org.firstinspires.ftc.teamcode.aimv3.RobotConfig.TICKS_PER_FLYWHEEL_REV;
    private static final double FEED_DIRECTION = org.firstinspires.ftc.teamcode.aimv3.RobotConfig.FEED_DIRECTION;

    private DcMotorEx launcher;
    private DcMotor transfer, intake;
    private double launcherRpm = START_RPM;
    private boolean lastUp, lastDown;
    private double appliedP = Double.NaN, appliedRawF = Double.NaN, appliedF = Double.NaN, voltage = Double.NaN;
    private long lastVoltageNs;

    /** Same gains and voltage compensation as LauncherController (RobotConfig Tuning KP / KF / VOLTAGE_COMP_F). */
    private void applyGains(long now) {
        if (now - lastVoltageNs >= 200_000_000L) { // 5 Hz
            lastVoltageNs = now;
            double v = Double.POSITIVE_INFINITY;
            for (VoltageSensor s : hardwareMap.voltageSensor) {
                double x = s.getVoltage();
                if (x > 0) v = Math.min(v, x);
            }
            voltage = Double.isFinite(v) ? v : Double.NaN;
        }
        double p = RobotConfig.Tuning.KP, f = RobotConfig.Tuning.KF;
        double effF = RobotConfig.Tuning.VOLTAGE_COMP_F && Double.isFinite(voltage) && voltage > 6
                ? f * RobotConfig.Tuning.NOMINAL_VOLTAGE / voltage : f;
        if (p != appliedP || f != appliedRawF || !Double.isFinite(appliedF)
                || Math.abs(effF - appliedF) > Math.max(1e-9, RobotConfig.Tuning.F_UPDATE_FRACTION * Math.abs(appliedF))) {
            launcher.setVelocityPIDFCoefficients(p, RobotConfig.Tuning.KI, RobotConfig.Tuning.KD, effF);
            appliedP = p;
            appliedRawF = f;
            appliedF = effF;
        }
    }

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");

        launcher.setDirection(org.firstinspires.ftc.teamcode.aimv3.RobotConfig.FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp) launcherRpm += STEP_RPM;
        if (gamepad1.dpad_down && !lastDown) launcherRpm -= STEP_RPM;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        launcherRpm = Math.max(MIN_RPM, Math.min(MAX_RPM, launcherRpm));

        // transfer feeding (LB): intake pushes along at ~50% inward
        intake.setPower(IntakeSystem.withTransferAssist(gamepad1.right_trigger - gamepad1.left_trigger, gamepad1.left_bumper));
        applyGains(System.nanoTime());
        launcher.setVelocity(gamepad1.right_bumper ? launcherRpm * TICKS_PER_REV / 60 : 0); // RPM -> ticks/s
        transfer.setPower(gamepad1.left_bumper ? FEED_DIRECTION : 0);

        telemetry.addData("Launcher target / actual (RPM)", "%.0f / %.0f",
                gamepad1.right_bumper ? launcherRpm : 0, launcher.getVelocity() * 60 / TICKS_PER_REV);
        telemetry.addData("Launcher set speed RPM (D-pad)", "%.0f", launcherRpm);
        telemetry.addData("Transfer", gamepad1.left_bumper ? "FEEDING" : "off");
        telemetry.addData("Intake power", "%.2f", intake.getPower());
        telemetry.update();
    }

    @Override
    public void stop() {
        launcher.setPower(0);
        transfer.setPower(0);
        intake.setPower(0);
    }
}
