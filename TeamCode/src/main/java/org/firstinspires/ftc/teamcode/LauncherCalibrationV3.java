package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import android.util.Log;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.biobuzz.DefenseArm;
import org.firstinspires.ftc.teamcode.biobuzz.Edge;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Launcher calibration (velocity AND hood servo position vs distance) with BioBuzzTeleOp's launcher controls
 * (no driving, no driver intake) and odometry distance.
 * <p>
 * At INIT (and again at START) Pedro's pose is set to START_X / START_Y / START_HEADING_DEG. Place the robot there,
 * then push it by hand (drive motors FLOAT) to each test spot: "Distance to hive" is the horizontal distance from
 * the launcher exit to HIVE_X / HIVE_Y, from odometry. No tape measure needed.
 * <p>
 * At each spot: tune RPM + hood until shots score, then G1 A records (ball, distance, RPM, hood servo position, TOF).
 * Records go to telemetry (paste-ready arrays per ball, sorted by distance) and logcat (tag LauncherCal). No file.
 * Records are kept in memory ACROSS RUNS of this OpMode (STOP / re-INIT keeps them); they are lost only when the
 * Robot Controller app restarts or code is re-deployed (Sloth reload). Set CLEAR_RECORDS in Panels to start over.
 * <p>
 * ===================== CONTROLS =====================
 * GAMEPAD 1
 * Left bumper ....... SHOOT (hold): continuous transfer once the wheel is above MANUAL_FEED_MIN_RPM (as in TeleOp
 *                     manual mode). The intake motor runs at LauncherPFTunerStandalone.INTAKE_ASSIST_POWER while
 *                     the transfer runs (same as the standalone tuner). Starts the TOF timer.
 * D-pad up / down ... RPM +/- CAL_RPM_STEP          (calibration only; TeleOp has no gamepad RPM)
 * D-pad right / left  RPM +/- CAL_RPM_FINE_STEP
 * X ................. ball landed: stop the TOF timer (optional; rough, includes your reaction time)
 * A ................. RECORD this point
 * B ................. delete the last record
 * Y ................. switch ball label POLLEN / NECTAR (tags the records)
 * Options ........... re-set the pose to the calibration start (robot must be sitting there)
 * Spin on/off ....... RobotConfig.Tuning.MANUAL_SPIN in Panels (as in TeleOp). Editing MANUAL_SPIN_RPM in Panels
 *                     also sets the RPM.
 * <p>
 * GAMEPAD 2
 * A ................. defense arm
 * D-pad up / down ... hood up / down by HOOD_MANUAL_STEP (servo position; up = toward HOOD_SERVO_TOP)
 * D-pad right / left  hood up / down by HOOD_FINE_STEP
 * Hood is sent to HOOD_MANUAL_START at START; editing HOOD_SET in Panels also moves it.
 * ====================================================
 */
@Configurable
@TeleOp(name = "Launcher Calibration V3", group = "Tuning")
public final class LauncherCalibrationV3 extends OpMode {
    // ---- live in Panels ----
    /** Pose set at INIT and START. Heading -90 = launcher facing the blue hive (toward -y). */
    public static double START_X = 84.758, START_Y = 135, START_HEADING_DEG = -90;
    /** Blue starting hive point that distance is measured to. */
    public static double HIVE_X = 84.758, HIVE_Y = 88.444;
    /** Fine hood step (servo position) for G2 D-pad right/left. */
    public static double HOOD_FINE_STEP = .002;
    /** Set a hood servo position from Panels (clamped to HOOD_SERVO_TOP..BOTTOM). NaN = unused. */
    public static double HOOD_SET = Double.NaN;
    /** Flywheel RPM at START (calibration only; TeleOp keeps RobotConfig.Tuning.MANUAL_SPIN_RPM). */
    public static double START_RPM = 2000;
    /** Set true in Panels to delete every saved record (resets itself to false). */
    public static boolean CLEAR_RECORDS = false;

    /** One recorded calibration point. Hood is a raw servo position; TOF is NaN if not timed. */
    private static final class Point {
        final Calibration.Ball ball;
        final double distance, rpmSet, rpmActual, hood, tof;

        Point(Calibration.Ball ball, double distance, double rpmSet, double rpmActual, double hood, double tof) {
            this.ball = ball;
            this.distance = distance;
            this.rpmSet = rpmSet;
            this.rpmActual = rpmActual;
            this.hood = hood;
            this.tof = tof;
        }
    }

    private Follower follower;
    private LauncherController launcher;
    private String launcherError;
    private DcMotor intakeMotor;
    private double lastIntakePower = Double.NaN;
    private DefenseArm defense;
    private Servo hood;                    // direct hood servo; used only when the launcher can't move it (fixed hood / launcher error)
    private double hoodPos = Double.NaN;   // NaN = not commanded yet
    private double rpm, lastPanelsRpm = Double.NaN, lastPanelsHood = Double.NaN;
    private Calibration.Ball ball = DEFAULT_BALL == null ? Calibration.Ball.POLLEN : DEFAULT_BALL; // label only: one table for now
    /** Static: survives STOP and re-INIT of this OpMode (until an app restart or code re-deploy). */
    private static final List<Point> points = new ArrayList<>();
    private long shotStart;                // first loop the transfer ran after an LB press (0 = none)
    private double tof = Double.NaN;       // last timed TOF, cleared after recording or a new shot
    private boolean wasShooting;
    private String recordNote = "";
    private Pose pose = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    private long lastLoop, lastVoltage;
    private double loopEma, voltage = Double.NaN;
    private final Edge g1up = new Edge(), g1down = new Edge(), g1right = new Edge(), g1left = new Edge(), g1options = new Edge();
    private final Edge g1a = new Edge(), g1b = new Edge(), g1x = new Edge(), g1y = new Edge();
    private final Edge g2a = new Edge();

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry); // Panels (graphable) + Driver Hub
        if (BULK_CACHING == BulkCaching.AUTO)
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        follower = Constants.create(hardwareMap);
        resetPose();
        try {
            launcher = new LauncherController(hardwareMap);
        } catch (RuntimeException e) {
            launcherError = e.getMessage();
        }
        intakeMotor = hardwareMap.tryGet(DcMotor.class, TeleOpConfig.INTAKE);
        defense = new DefenseArm(hardwareMap);
        hood = hardwareMap.tryGet(Servo.class, HOOD);
    }

    private void resetPose() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
    }

    @Override
    public void init_loop() {
        follower.update();
        pose = follower.pose();
        telemetry.addLine("PLACE ROBOT AT the calibration start, launcher facing the hive:");
        telemetry.addData("Start pose", "%.3f, %.3f, %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addData("Launcher", launcherError == null ? "ok" : "ERROR: " + launcherError);
        addPoseTelemetry();
        telemetry.addLine("The pose is set again at START.");
        telemetry.update();
    }

    @Override
    public void start() {
        resetPose();
        follower.update();
        floatDrive(); // after Pedro's first idle update, so the robot can be pushed by hand
        rpm = clampRpm(START_RPM);
        lastPanelsRpm = MANUAL_SPIN_RPM;
        lastPanelsHood = HOOD_SET;
        setHood(Double.isFinite(HOOD_SET) ? HOOD_SET : TeleOpConfig.Tuning.HOOD_MANUAL_START); // known hood from the start
    }

    public static double REPEAT_DELAY_S = .4, REPEAT_EVERY_S = .06;
    private long hoodDpadHeldSince, hoodLastRepeat;

    /** Moves the hood servo (clamped to the measured travel limits). */
    private void setHood(double position) {
        double p = clampHoodServo(position);
        if (!Double.isFinite(p)) return;
        HOOD_SET = p;
        lastPanelsHood = p;
        if (launcher != null && !HOOD_FIXED_HARDWARE) {
            if (launcher.setHoodManual(p)) hoodPos = p;
        } else if (hood != null) {
            hood.setPosition(p);
            hoodPos = p;
        }
    }

    private void handleHoodInput(long now) {
        if (HOOD_SET != lastPanelsHood && !(Double.isNaN(HOOD_SET) && Double.isNaN(lastPanelsHood))) {
            if (Double.isFinite(HOOD_SET)) setHood(HOOD_SET);
            else lastPanelsHood = HOOD_SET;
        }

        // D-pad up = move toward HOOD_SERVO_TOP (.030, smaller number -> dir = -1)
        // D-pad down = move toward HOOD_SERVO_BOTTOM (.480, larger number -> dir = +1)
        int dir = gamepad2.dpad_up ? -1 : gamepad2.dpad_down ? 1 : 0;
        boolean fine = gamepad2.left_bumper || gamepad2.dpad_right || gamepad2.dpad_left;

        if (dir == 0) {
            hoodDpadHeldSince = 0;
            return;
        }

        boolean step = false;
        if (hoodDpadHeldSince == 0) {
            hoodDpadHeldSince = now;
            hoodLastRepeat = now;
            step = true;
        } else if ((now - hoodDpadHeldSince) * 1e-9 > REPEAT_DELAY_S && (now - hoodLastRepeat) * 1e-9 > REPEAT_EVERY_S) {
            hoodLastRepeat = now;
            step = true;
        }

        if (step) {
            double current = Double.isFinite(hoodPos) ? hoodPos : clampHoodServo(TeleOpConfig.Tuning.HOOD_MANUAL_START);
            double stepSize = fine ? HOOD_FINE_STEP : TeleOpConfig.Tuning.HOOD_MANUAL_STEP;
            setHood(current + dir * stepSize);
        }
    }

    /** No driving here: let the wheels roll freely. */
    private void floatDrive() {
        for (String name : new String[]{TeleOpConfig.LEFT_FRONT, TeleOpConfig.LEFT_BACK, TeleOpConfig.RIGHT_FRONT, TeleOpConfig.RIGHT_BACK}) {
            DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
            if (m != null) {
                m.setPower(0);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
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
        follower.update();
        if (g1options.pressed(gamepad1.options)) {
            resetPose();
            follower.update();
        }
        pose = follower.pose();

        // ---------- gamepad 2: operator (TeleOp layout) ----------
        if (g2a.pressed(gamepad2.a)) defense.toggle();
        handleHoodInput(now);

        // ---------- RPM: Panels MANUAL_SPIN_RPM edits win, G1 D-pad steps ----------
        if (MANUAL_SPIN_RPM != lastPanelsRpm) {
            lastPanelsRpm = MANUAL_SPIN_RPM;
            rpm = MANUAL_SPIN_RPM;
        }
        if (g1up.pressed(gamepad1.dpad_up)) rpm += CAL_RPM_STEP;
        if (g1down.pressed(gamepad1.dpad_down)) rpm -= CAL_RPM_STEP;
        if (g1right.pressed(gamepad1.dpad_right)) rpm += CAL_RPM_FINE_STEP;
        if (g1left.pressed(gamepad1.dpad_left)) rpm -= CAL_RPM_FINE_STEP;
        rpm = clampRpm(rpm);

        // ---------- launcher: TeleOp manual mode ----------
        boolean shootHeld = gamepad1.left_bumper;
        if (launcher != null) {
            if (VOLTAGE_COMP_F && now - lastVoltage >= 200_000_000L) {
                lastVoltage = now;
                voltage = readVoltage();
                launcher.setBatteryVoltage(voltage);
            }
            launcher.setLoopPeriod(loopEma * 1e-3);
            launcher.updateManual(rpm, MANUAL_SPIN, shootHeld, now);
        }
        // Intake motor follows the transfer at the standalone tuner's assist power; no driver intake control.
        double intakePower = launcher != null && launcher.transferRunning()
                ? Math.max(-1, Math.min(1, LauncherPFTunerStandalone.INTAKE_ASSIST_POWER)) : 0;
        if (intakeMotor != null && intakePower != lastIntakePower) {
            intakeMotor.setPower(intakePower);
            lastIntakePower = intakePower;
        }

        // ---------- recording ----------
        boolean shooting = launcher != null && launcher.transferRunning();
        if (shooting && !wasShooting) {
            shotStart = now;
            tof = Double.NaN;
        }
        wasShooting = shooting;
        if (g1x.pressed(gamepad1.x) && shotStart != 0)
            tof = Math.max(0, (now - shotStart) * 1e-9 - RELEASE_DELAY); // feeder start -> landing, minus release delay
        if (g1y.pressed(gamepad1.y))
            ball = ball == Calibration.Ball.POLLEN ? Calibration.Ball.NECTAR : Calibration.Ball.POLLEN;
        if (g1a.pressed(gamepad1.a)) record();
        if (g1b.pressed(gamepad1.b) && !points.isEmpty()) {
            Point p = points.remove(points.size() - 1);
            recordNote = String.format(Locale.US, "deleted %s %.1f in", p.ball, p.distance);
        }
        if (CLEAR_RECORDS) {
            CLEAR_RECORDS = false;
            points.clear();
            recordNote = "all records cleared";
        }

        // ---------- telemetry ----------
        telemetry.addData("DISTANCE TO HIVE (in)", distanceToHive()); // plain number so Panels can graph it
        addPoseTelemetry();
        telemetry.addLine("===== LAUNCHER =====");
        if (launcher == null) telemetry.addData("Launcher", "UNAVAILABLE: " + launcherError);
        else {
            telemetry.addData("Target RPM", rpm);
            telemetry.addData("Actual RPM", launcher.lastMeasuredRpm());
            telemetry.addData("Spin", MANUAL_SPIN ? "ON" : "OFF (set RobotConfig.Tuning.MANUAL_SPIN in Panels)");
            telemetry.addData("Launcher", launcher.status());
        }
        telemetry.addData("Intake assist", intakeMotor == null ? "intake motor not found" : String.format(java.util.Locale.US, "%.2f", intakePower));
        telemetry.addData("Hood servo", launcher == null && hood == null ? "not found"
                : Double.isFinite(hoodPos) ? String.format(java.util.Locale.US, "%.3f", hoodPos) : "not set");
        telemetry.addData("Hood servo position", hoodPos); // plain number so Panels can graph it
        telemetry.addData("Defense", defense.status());
        telemetry.addLine("===== RECORDING =====");
        telemetry.addData("Ball label (G1 Y)", ball);
        telemetry.addData("TOF (G1 X at landing)", Double.isFinite(tof) ? String.format(Locale.US, "%.2f s", tof) : "not timed");
        telemetry.addData("Records", points.size() + (recordNote.isEmpty() ? "" : " (" + recordNote + ")"));
        for (Calibration.Ball b : Calibration.Ball.values()) addTable(b);
        telemetry.addData("Loop ms", loopEma);
        telemetry.addLine("G1: LB shoot, D-pad RPM, A record, B undo, Y ball, X landed, Options re-set pose. G2: D-pad hood (L/R fine), A defense.");
        telemetry.update();
    }

    private void record() {
        if (launcher == null || !Double.isFinite(hoodPos)) {
            recordNote = launcher == null ? "no launcher" : "hood not set";
            return;
        }
        Point p = new Point(ball, distanceToHive(), rpm, launcher.lastMeasuredRpm(), hoodPos, tof);
        points.add(p);
        tof = Double.NaN;
        String line = String.format(Locale.US, "%s,%.2f,%.0f,%.0f,%.4f,%.3f,%.2f,%.2f,%.1f",
                p.ball, p.distance, p.rpmSet, p.rpmActual, p.hood, p.tof, pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        Log.i("LauncherCal", line);
        recordNote = String.format(Locale.US, "saved #%d: %.1f in, %.0f RPM, hood %.3f", points.size(), p.distance, p.rpmSet, p.hood);
    }

    /** Paste-ready arrays for one ball, sorted by distance. */
    private void addTable(Calibration.Ball b) {
        List<Point> rows = new ArrayList<>();
        for (Point p : points) if (p.ball == b) rows.add(p);
        if (rows.isEmpty()) return;
        Collections.sort(rows, (p, q) -> Double.compare(p.distance, q.distance));
        StringBuilder d = new StringBuilder(), r = new StringBuilder(), h = new StringBuilder(), t = new StringBuilder();
        for (int i = 0; i < rows.size(); i++) {
            String sep = i == 0 ? "" : ", ";
            Point p = rows.get(i);
            d.append(sep).append(String.format(Locale.US, "%.1f", p.distance));
            r.append(sep).append(String.format(Locale.US, "%.0f", p.rpmSet));
            h.append(sep).append(String.format(Locale.US, "%.3f", p.hood));
            t.append(sep).append(Double.isFinite(p.tof) ? String.format(Locale.US, "%.2f", p.tof) : "Double.NaN");
        }
        // Exactly the four lines in Calibration.Nectar (paste over them).
        telemetry.addLine(b + " (" + rows.size() + " points), paste into Calibration.Nectar:");
        telemetry.addLine("distances = {" + d + "},");
        telemetry.addLine("rpm       = {" + r + "},");
        telemetry.addLine("hoodServo = {" + h + "},");
        telemetry.addLine("tof       = {" + t + "};");
    }

    /** Horizontal distance from the launcher exit (RobotConfig.SHOOTER, robot frame) to the hive point. */
    private double distanceToHive() {
        Vec exit = launcherExit();
        return Math.hypot(HIVE_X - exit.x, HIVE_Y - exit.y);
    }

    private Vec launcherExit() {
        return new Vec(pose.x(), pose.y(), 0).add(new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(pose.heading()));
    }

    private void addPoseTelemetry() {
        Vec exit = launcherExit();
        double dx = HIVE_X - exit.x, dy = HIVE_Y - exit.y;
        double aimError = Vec.wrap(Math.atan2(dy, dx) - (pose.heading() + SHOOTER_YAW));
        telemetry.addData("Hive offset", "dx %.2f, dy %.2f in (distance %.2f in)", dx, dy, Math.hypot(dx, dy));
        telemetry.addData("Pose x / y / heading", "%.2f / %.2f / %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aim error (launcher vs hive)", "%.1f deg (+ = hive is to the left)", Math.toDegrees(aimError));
    }

    private static double clampRpm(double r) {
        double lo = Math.max(MIN_RPM, MANUAL_MIN_RPM), hi = Math.min(MAX_RPM, MANUAL_MAX_RPM);
        return Double.isFinite(r) ? Math.max(lo, Math.min(hi, r)) : lo;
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
        try {
            if (launcher != null) launcher.stop();
        } finally {
            if (intakeMotor != null) intakeMotor.setPower(0);
            if (follower != null) follower.stop();
        }
    }
}
