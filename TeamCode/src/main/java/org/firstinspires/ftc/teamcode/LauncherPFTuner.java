package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;

/**
 * Quick flywheel P + F tuner (SDK velocity PIDF, I = D = 0). Edit P, F and the targets live in Panels.
 *
 * GAMEPAD 1
 *   A ........ spin on/off (at TARGET_TPS)
 *   Y ........ jump between TARGET_TPS and ALT_TPS (step response)
 *   B (hold) . full power, no PIDF: measures max ticks/s and suggests F = 32767 / max
 *   RT ....... run the transfer (feed balls to see dip and recovery)
 *
 * Tuning: 1) hold B a few seconds, copy the suggested F. 2) with P = 0, F alone should land near the target.
 * 3) raise P until the step / ball-dip recovery is fast without overshoot or oscillation. Put the result in RobotConfig KP / KF.
 */
@Configurable
@TeleOp(name="Launcher P+F Tuner",group="Tuning")
public final class LauncherPFTuner extends OpMode {
    public static double P=Tuning.KP, F=Tuning.KF, TARGET_TPS=1350, ALT_TPS=1000;
    /** Transfer power while RT is held, -1..1. Starts at RobotConfig FEED_DIRECTION; flip the sign if it feeds backwards. */
    public static double TRANSFER_POWER=1;
    private DcMotorEx flywheel;
    private DcMotor transfer;
    private boolean spinning,useAlt,pa,py;
    private double appliedP=Double.NaN,appliedF=Double.NaN,maxTps,peakOvershoot;

    @Override public void init(){
        telemetry=PanelsTelemetryBridge.withPanels(telemetry);
        flywheel=hardwareMap.get(DcMotorEx.class,FLYWHEEL);
        flywheel.setDirection(FLYWHEEL_REVERSED?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer=hardwareMap.tryGet(DcMotor.class,FEEDER);
    }

    @Override public void loop(){
        if(gamepad1.a&&!pa){spinning=!spinning;peakOvershoot=0;}
        if(gamepad1.y&&!py){useAlt=!useAlt;peakOvershoot=0;}
        pa=gamepad1.a;py=gamepad1.y;
        double target=useAlt?ALT_TPS:TARGET_TPS,tps=flywheel.getVelocity();

        if(gamepad1.b){ // open-loop max speed test
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setPower(1);
            maxTps=Math.max(maxTps,tps);
            appliedP=Double.NaN; // re-apply PIDF
        }else{
            if(flywheel.getMode()!=DcMotor.RunMode.RUN_USING_ENCODER)flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if(P!=appliedP||F!=appliedF){flywheel.setVelocityPIDFCoefficients(P,0,0,F);appliedP=P;appliedF=F;}
            if(spinning)flywheel.setVelocity(target);else flywheel.setPower(0);
            if(spinning)peakOvershoot=Math.max(peakOvershoot,tps-target);
        }
        if(transfer!=null) transfer.setPower(gamepad1.right_trigger>.5?Math.max(-1,Math.min(1,TRANSFER_POWER)):0);

        telemetry.addData("Mode",gamepad1.b?"FULL POWER (max test)":spinning?"spinning":"off");
        telemetry.addData("Target tps",target);
        telemetry.addData("Actual tps",tps);
        telemetry.addData("Error tps",spinning?target-tps:0);
        telemetry.addData("Peak overshoot tps",peakOvershoot);
        telemetry.addData("Actual RPM","%.0f",tps*60/TICKS_PER_FLYWHEEL_REV);
        telemetry.addData("P / F",P+" / "+F);
        telemetry.addData("Max tps (hold B)",maxTps);
        telemetry.addData("Suggested F",maxTps>0?String.format("%.2f",32767/maxTps):"hold B to measure");
        telemetry.addData("Transfer",transfer==null?"not found ("+FEEDER+")":"RT to feed at "+TRANSFER_POWER);
        telemetry.update();
    }

    @Override public void stop(){
        if(flywheel!=null) {flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);flywheel.setPower(0);}
        if(transfer!=null) transfer.setPower(0);
    }
}
