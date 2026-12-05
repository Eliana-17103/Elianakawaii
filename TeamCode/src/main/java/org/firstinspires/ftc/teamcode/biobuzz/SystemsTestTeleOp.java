package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Minimal launcher / transfer / intake TeleOp, mapped to gamepad1 like BioBuzzTeleOp's manual mode.
 * <p>
 * GAMEPAD 1
 * Left / right trigger ... intake in / out (left trigger = negative power = in)
 * Right bumper ........... launcher spin (hold) at the D-pad speed
 * Left bumper ............ transfer feed (hold)
 * D-pad up / down ........ launcher speed +/- 20 ticks/s
 */
@TeleOp(name = "Mechanism Test (launcher/transfer/intake)", group = "TeleOp")
public final class SystemsTestTeleOp extends OpMode {
    private static final double START_TPS = 1320, MIN_TPS = 0, MAX_TPS = 2500, STEP_TPS = 20;
    private static final double FEED_DIRECTION = org.firstinspires.ftc.teamcode.aimv3.RobotConfig.FEED_DIRECTION;

    private DcMotorEx launcher;
    private DcMotor transfer, intake;
    private double launcherTps = START_TPS;
    private boolean lastUp, lastDown;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");

        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp) launcherTps += STEP_TPS;
        if (gamepad1.dpad_down && !lastDown) launcherTps -= STEP_TPS;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        launcherTps = Math.max(MIN_TPS, Math.min(MAX_TPS, launcherTps));

        // transfer feeding (LB): intake pushes along at ~50% inward
        intake.setPower(IntakeSystem.withTransferAssist(gamepad1.right_trigger - gamepad1.left_trigger, gamepad1.left_bumper));
        launcher.setVelocity(gamepad1.right_bumper ? launcherTps : 0);
        transfer.setPower(gamepad1.left_bumper ? FEED_DIRECTION : 0);

        telemetry.addData("Launcher target / actual (ticks/s)", "%.0f / %.0f",
                gamepad1.right_bumper ? launcherTps : 0, launcher.getVelocity());
        telemetry.addData("Launcher set speed (D-pad)", "%.0f", launcherTps);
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
