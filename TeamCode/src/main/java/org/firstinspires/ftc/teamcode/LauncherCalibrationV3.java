package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.*;
import org.firstinspires.ftc.teamcode.aimv3.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
/** Bench calibration only: no drivetrain commands. Measure distance and TOF externally. */
@TeleOp(name="Launcher Calibration V3",group="Tuning")
public final class LauncherCalibrationV3 extends OpMode {
    private LauncherController launcher;
    private double rpm=MIN_RPM,hood=HOOD_MIN;
    private boolean up,down,left,right;
    @Override public void init(){launcher=new LauncherController(hardwareMap);}
    @Override public void loop(){
        if(!gamepad1.x){ // change settings only with motor disarmed
            if(gamepad1.dpad_up&&!up)rpm+=100;
            if(gamepad1.dpad_down&&!down)rpm-=100;
            if(gamepad1.dpad_right&&!right)hood+=1;
            if(gamepad1.dpad_left&&!left)hood-=1;
        }
        rpm=Vec.clamp(rpm,MIN_RPM,MAX_RPM);hood=HOOD_FIXED_HARDWARE?FIXED_HOOD_DEG:Vec.clamp(hood,HOOD_MIN,HOOD_MAX);
        up=gamepad1.dpad_up;down=gamepad1.dpad_down;left=gamepad1.dpad_left;right=gamepad1.dpad_right;
        ShotSolver.Solution s=new ShotSolver.Solution();s.rpm=rpm;s.hood=hood;s.valid=true;
        launcher.update(s,gamepad1.x,true,gamepad1.right_trigger>.5,System.nanoTime());
        telemetry.addData("RPM set/actual","%.0f / %.0f",rpm,launcher.measuredRpm());
        telemetry.addData("hood degrees",hood);telemetry.addData("hardware enabled",SHOOTER_VERIFIED);
        telemetry.addData("ready",launcher.ready());telemetry.addLine("Release X to adjust. X spins; RT requests feed. Measure range and flight time externally.");telemetry.update();
    }
    @Override public void stop(){if(launcher!=null)launcher.stop();}
}
