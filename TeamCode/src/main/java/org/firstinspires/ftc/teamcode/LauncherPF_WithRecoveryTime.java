 package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Flywheel P/F tuner with gamepad feeding and automatic single-shot recovery timing. */
@TeleOp(name = "Launcher PF with Recovery Time", group = "Tuning")
public class LauncherPF_WithRecoveryTime extends LinearOpMode {

    // All velocity measurements are motor ENCODER TICKS PER SECOND (TPS).
    private static final double DIP_THRESHOLD_TPS = 50.0;
    private static final double RECOVER_TOLERANCE_TPS = 15.0;
    private static final long STABLE_NS = 100_000_000L;  // 100 ms
    private static final long WAIT_TIMEOUT_NS = 2_000_000_000L;
    private static final long RECOVERY_TIMEOUT_NS = 3_000_000_000L;

    @Override
    public void runOpMode() {
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setPower(0);

        // Replace these initial values with your previously tuned values if desired.
        double p = 0.0;
        double f = 11.7;
        double targetTps = 1500.0;
        boolean enabled = false;

        launcher.setVelocityPIDFCoefficients(p, 0.0, 0.0, f);
        launcher.setVelocity(0.0);

        // State: 0 = ready, 1 = waiting for the ball's velocity dip,
        //        2 = measuring recovery. One measurement per trigger press.
        int shotState = 0;
        boolean previousFeeding = false;
        double baselineTps = 0.0;
        double minTps = 0.0;
        double lastDipTps = Double.NaN;
        double lastRecoveryMs = Double.NaN;
        long feedStartNs = 0L;
        long dipStartNs = 0L;
        long stableStartNs = 0L;
        String shotStatus = "Ready";

        boolean oldA = false, oldB = false, oldX = false, oldY = false;
        boolean oldLB = false, oldRB = false, oldUp = false, oldDown = false;

        telemetry.addLine("A = flywheel ON / B = OFF");
        telemetry.addLine("Y/X = F +/-0.2; RB/LB = P +/-0.25");
        telemetry.addLine("D-pad up/down = target +/-100 TPS");
        telemetry.addLine("Hold right trigger = transfer at -1.0");
        telemetry.addLine("Feed ONE ball per trigger press for recovery timing.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            transfer.setPower(0);
            launcher.setVelocity(0);
            return;
        }

        try {
            while (opModeIsActive()) {
                boolean a = gamepad1.a;
                boolean b = gamepad1.b;
                boolean x = gamepad1.x;
                boolean y = gamepad1.y;
                boolean lb = gamepad1.left_bumper;
                boolean rb = gamepad1.right_bumper;
                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;

                if (a && !oldA) enabled = true;
                if (b && !oldB) enabled = false;

                boolean gainsChanged = false;
                boolean targetChanged = false;
                if (y && !oldY) { f += 0.2; gainsChanged = true; }
                if (x && !oldX) { f = Math.max(0, f - 0.2); gainsChanged = true; }
                if (rb && !oldRB) { p += 0.25; gainsChanged = true; }
                if (lb && !oldLB) { p = Math.max(0, p - 0.25); gainsChanged = true; }
                if (up && !oldUp) {
                    targetTps = Math.min(2800, targetTps + 100);
                    targetChanged = true;
                }
                if (down && !oldDown) {
                    targetTps = Math.max(0, targetTps - 100);
                    targetChanged = true;
                }

                oldA = a; oldB = b; oldX = x; oldY = y;
                oldLB = lb; oldRB = rb; oldUp = up; oldDown = down;

                if (gainsChanged) {
                    launcher.setVelocityPIDFCoefficients(p, 0.0, 0.0, f);
                }

                double commandedTps = enabled ? targetTps : 0.0;
                launcher.setVelocity(commandedTps);
                double actualTps = launcher.getVelocity(); // DECLARED BEFORE use below

                boolean feeding = enabled && gamepad1.right_trigger > 0.25;
                transfer.setPower(feeding ? -1.0 : 0.0);
                long now = System.nanoTime();

                // Cancel any unfinished measurement if tuning changed or motor stopped.
                if (!enabled || gainsChanged || targetChanged) {
                    shotState = 0;
                    shotStatus = enabled ? "Ready (setting changed)" : "Flywheel OFF";
                } else if (feeding && !previousFeeding) {
                    // Only arm a measurement on a new trigger press.
                    baselineTps = actualTps;
                    minTps = actualTps;
                    feedStartNs = now;
                    shotState = 1;
                    shotStatus = "Waiting for dip";
                }

                if (shotState == 1) {
                    if (actualTps <= baselineTps - DIP_THRESHOLD_TPS) {
                        dipStartNs = now;
                        minTps = actualTps;
                        stableStartNs = 0L;
                        shotState = 2;
                        shotStatus = "Recovering";
                    } else if (now - feedStartNs > WAIT_TIMEOUT_NS) {
                        shotState = 0;
                        shotStatus = "No shot detected";
                    }
                } else if (shotState == 2) {
                    minTps = Math.min(minTps, actualTps);

                    if (Math.abs(actualTps - baselineTps) <= RECOVER_TOLERANCE_TPS) {
                        if (stableStartNs == 0L) stableStartNs = now;
                        if (now - stableStartNs >= STABLE_NS) {
                            lastRecoveryMs = (stableStartNs - dipStartNs) / 1_000_000.0;
                            lastDipTps = baselineTps - minTps;
                            shotState = 0;
                            shotStatus = "Recovered";
                        }
                    } else {
                        stableStartNs = 0L;
                    }

                    if (shotState == 2 && now - dipStartNs > RECOVERY_TIMEOUT_NS) {
                        shotState = 0;
                        shotStatus = "Recovery timed out";
                    }
                }
                previousFeeding = feeding;

                // Recovery results first so they are easy to see on Driver Station.
                telemetry.addData("Shot status", shotStatus);
                telemetry.addData("Last dip TPS", Double.isNaN(lastDipTps)
                        ? "---" : String.format("%.0f", lastDipTps));
                telemetry.addData("Recovery ms", Double.isNaN(lastRecoveryMs)
                        ? "---" : String.format("%.0f", lastRecoveryMs));
                telemetry.addData("Flywheel", enabled ? "ON" : "OFF");
                telemetry.addData("Transfer", feeding ? "FEEDING (-1.0)" : "OFF");
                telemetry.addData("Target TPS", "%.0f", targetTps);
                telemetry.addData("Actual TPS", "%.1f", actualTps);
                telemetry.addData("Velocity error TPS", "%.1f", commandedTps - actualTps);
                telemetry.addData("P (RB/LB)", "%.2f", p);
                telemetry.addData("F (Y/X)", "%.2f", f);
                telemetry.addLine("A ON | B OFF | hold RT to feed ONE ball");
                telemetry.update();

                sleep(20);
            }
        } finally {
            transfer.setPower(0);
            launcher.setVelocity(0);
            launcher.setPower(0);
        }
    }
}