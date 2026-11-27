package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.aim.HiveAutoAim;
import org.firstinspires.ftc.teamcode.aim.HiveGeometry.Alliance;
import org.firstinspires.ftc.teamcode.aim.LauncherController;
import org.firstinspires.ftc.teamcode.aim.LauncherController.ShotMode;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

@TeleOp(name = "TeleOp1_5", group = "TeleOp")
public class TeleOp1_5 extends OpMode {
    private static final Alliance ALLIANCE = Alliance.RED;
    private static final boolean ROBOT_CENTRIC = false;   // field-centric keeps translation true while turning
    private static final double FIELD_OFFSET_RAD = 0.0;

    private Follower follower;
    private HiveAutoAim aim;
    private LauncherController launcher;
    private Command faceHive, spin;
    private boolean prevX, prevY, prevDpadUp, prevDpadDown, prevDpadLeft, prevDpadRight;

    @Override public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72, 72, 0));
        aim = new HiveAutoAim(follower, ALLIANCE);

        launcher = new LauncherController(
                hardwareMap.get(DcMotorEx.class, "flywheel"),
                hardwareMap.get(Servo.class, "hood"));

        faceHive = aim.faceHive();
        aim.setTimeOfFlight(launcher::tof);                 // SOTM needs time of flight
        spin = launcher.track(aim::getShooterDistanceIn);   // already the virtual-target distance when SOTM is on
    }

    @Override public void start() { }

    @Override public void loop() {
        follower.update();
        aim.periodic();                                     // velocity estimate: call every loop

        boolean x = gamepad1.x, y = gamepad1.y;
        if (x && !prevX) { faceHive.schedule(); spin.schedule(); }   // hold X: aim + spin up
        if (!x && prevX) { faceHive.cancel();   spin.cancel(); }
        if (y && !prevY) aim.toggleUpCell();

        // A/B test helpers (dpad): up = BOTH, down = VELOCITY_ONLY, left = HOOD_ONLY
        if (gamepad1.dpad_up   && !prevDpadUp)   launcher.setMode(ShotMode.BOTH);
        if (gamepad1.dpad_down && !prevDpadDown) launcher.setMode(ShotMode.VELOCITY_ONLY);
        if (gamepad1.dpad_left && !prevDpadLeft) launcher.setMode(ShotMode.HOOD_ONLY);
        if (gamepad1.dpad_right && !prevDpadRight) aim.toggleSotm();   // dpad right: shoot-on-the-move on/off
        prevX = x; prevY = y;
        prevDpadUp = gamepad1.dpad_up; prevDpadDown = gamepad1.dpad_down;
        prevDpadLeft = gamepad1.dpad_left; prevDpadRight = gamepad1.dpad_right;

        Scheduler.execute();

        aim.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                ROBOT_CENTRIC, FIELD_OFFSET_RAD);

        boolean fireOk = aim.isAimedForShot() && launcher.isReady();   // gate your feeder on this
        telemetry.addData("SOTM", aim.isSotmActive());
        telemetry.addData("speed (in/s) / omega (rad/s)", "%.1f / %.2f", aim.getSpeedInPerS(), aim.getOmega());
        telemetry.addData("table dist (in) / static dist / lead", "%.1f / %.1f / %.1f",
                aim.getShooterDistanceIn(), aim.getStaticDistanceIn(), aim.getLeadIn());
        telemetry.addData("heading err (deg)", "%.2f", aim.errDeg);
        telemetry.addData("mode", launcher.mode());
        telemetry.addData("rpm target / actual", "%.0f / %.0f", launcher.targetRpm(), launcher.measuredRpm());
        telemetry.addData("hood target (deg)", "%.1f", launcher.targetHoodDeg());
        telemetry.addData("READY TO FIRE", fireOk);
        telemetry.update();
    }
}
