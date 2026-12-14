package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;

/**
 * Quick flywheel P + F tuner (SDK velocity PIDF, I = D = 0). Edit P, F and the targets live in Panels.
 *
 * GAMEPAD 1
 * Speeds are flywheel MOTOR RPM. P and F stay in the hub's own units (they act on ticks/s internally).
 *   A ........ spin on/off (at TARGET_RPM)
 *   Y ........ jump between TARGET_RPM and ALT_RPM (step response)
 *   B (hold) . full power, no PIDF: measures max speed and suggests F = 32767 / max ticks/s
 *   RT ....... run the transfer + intake assist (feed balls to see dip and recovery)
 *
 * Voltage compensation follows RobotConfig Tuning.VOLTAGE_COMP_F, exactly like LauncherController: when on, F is
 * "F at NOMINAL_VOLTAGE" and the hub gets F * NOMINAL_VOLTAGE / battery. The suggested F is scaled the same way.
 *
 * Tuning: 1) hold B a few seconds, copy the suggested F. 2) with P = 0, F alone should land near the target.
 * 3) raise P until the step / ball-dip recovery is fast without overshoot or oscillation. Put the result in RobotConfig KP / KF.
 */
@Configurable
@TeleOp(name="Launcher P+F Tuner",group="Tuning")
public final class LauncherPFTuner extends OpMode {
    public static double P=Tuning.KP, F=Tuning.KF, TARGET_RPM=2890, ALT_RPM=2140; // was 1350 / 1000 ticks/s
    /** Transfer power while RT is held, -1..1. Starts at RobotConfig FEED_DIRECTION; flip the sign if it feeds backwards. */
    public static double TRANSFER_POWER=1;
    /** Intake motor while the transfer runs (negative = in). Starts at the TeleOp's TRANSFER_INTAKE_POWER (-0.5). */
    public static double INTAKE_ASSIST_POWER=TeleOpConfig.Tuning.TRANSFER_INTAKE_POWER;
    private DcMotorEx flywheel;
    private DcMotor transfer,intake;
    private boolean spinning,useAlt,pa,py;
    private double appliedP=Double.NaN,appliedRawF=Double.NaN,appliedF=Double.NaN,maxRpm,maxRpmVoltage=Double.NaN,peakOvershoot;
    private double voltage=Double.NaN;private long lastVoltageNs;

    @Override public void init(){
        telemetry=new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(),telemetry); // Panels (graphable) + Driver Hub
        flywheel=hardwareMap.get(DcMotorEx.class,FLYWHEEL);
        flywheel.setDirection(FLYWHEEL_REVERSED?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer=hardwareMap.tryGet(DcMotor.class,FEEDER);
        intake=hardwareMap.tryGet(DcMotor.class,TeleOpConfig.INTAKE);
    }

    @Override public void loop(){
        if(gamepad1.a&&!pa){spinning=!spinning;peakOvershoot=0;}
        if(gamepad1.y&&!py){useAlt=!useAlt;peakOvershoot=0;}
        pa=gamepad1.a;py=gamepad1.y;
        long now=System.nanoTime();
        if(now-lastVoltageNs>=200_000_000L){lastVoltageNs=now;voltage=readVoltage();} // 5 Hz, like the TeleOp
        boolean comp=Tuning.VOLTAGE_COMP_F&&Double.isFinite(voltage)&&voltage>6;
        double target=useAlt?ALT_RPM:TARGET_RPM,rpm=toRpm(flywheel.getVelocity());

        if(gamepad1.b){ // open-loop max speed test
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setPower(1);
            if(Math.abs(rpm)>maxRpm){maxRpm=Math.abs(rpm);maxRpmVoltage=voltage;}
            appliedP=Double.NaN; // re-apply PIDF
        }else{
            if(flywheel.getMode()!=DcMotor.RunMode.RUN_USING_ENCODER)flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            double effF=comp?F*Tuning.NOMINAL_VOLTAGE/voltage:F;
            // Re-apply on any P/F edit; voltage-driven F drift only past F_UPDATE_FRACTION (same rule as LauncherController).
            if(P!=appliedP||F!=appliedRawF||!Double.isFinite(appliedF)
                    ||Math.abs(effF-appliedF)>Math.max(1e-9,Tuning.F_UPDATE_FRACTION*Math.abs(appliedF))){
                flywheel.setVelocityPIDFCoefficients(P,0,0,effF);appliedP=P;appliedRawF=F;appliedF=effF;
            }
            if(spinning)flywheel.setVelocity(toTps(target));else flywheel.setPower(0);
            if(spinning)peakOvershoot=Math.max(peakOvershoot,rpm-target);
        }
        boolean feeding=gamepad1.right_trigger>.5;
        if(transfer!=null) transfer.setPower(feeding?Math.max(-1,Math.min(1,TRANSFER_POWER)):0);
        if(intake!=null) intake.setPower(feeding?Math.max(-1,Math.min(1,INTAKE_ASSIST_POWER)):0);

        telemetry.addData("Mode",gamepad1.b?"FULL POWER (max test)":spinning?"spinning":"off");
        telemetry.addData("Target RPM",target);
        telemetry.addData("Actual RPM",rpm);
        telemetry.addData("Error RPM",spinning?target-rpm:0);
        telemetry.addData("Peak overshoot RPM",peakOvershoot);
        telemetry.addData("P / F",P+" / "+F);
        telemetry.addData("Battery V",voltage);
        telemetry.addData("F sent to hub",Tuning.VOLTAGE_COMP_F?String.format("%.2f (voltage comp on)",appliedF):String.format("%.2f (voltage comp off)",appliedF));
        telemetry.addData("Max RPM (hold B)",maxRpm);
        telemetry.addData("Suggested F",maxRpm>0?suggestedF():"hold B to measure");
        telemetry.addData("Transfer",transfer==null?"not found ("+FEEDER+")":"RT to feed at "+TRANSFER_POWER);
        telemetry.addData("Intake assist",intake==null?"not found ("+TeleOpConfig.INTAKE+")":"with RT at "+INTAKE_ASSIST_POWER);
        telemetry.update();
    }

    /** Raw F = 32767 / max ticks/s; with voltage comp on it is rescaled to NOMINAL_VOLTAGE using the battery at the max reading. */
    private String suggestedF(){
        double raw=32767/toTps(maxRpm);
        if(!Tuning.VOLTAGE_COMP_F||!(maxRpmVoltage>6))return String.format("%.2f",raw);
        return String.format("%.2f (at %.0f V; raw %.2f at %.2f V)",raw*maxRpmVoltage/Tuning.NOMINAL_VOLTAGE,Tuning.NOMINAL_VOLTAGE,raw,maxRpmVoltage);
    }

    private double readVoltage(){
        double v=Double.POSITIVE_INFINITY;
        for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(x>0)v=Math.min(v,x);}
        return Double.isFinite(v)?v:Double.NaN;
    }

    /** The hub's velocity control and getVelocity() work in encoder ticks/s; everything shown and set here is RPM. */
    private static double toRpm(double tps){return tps*60/TICKS_PER_FLYWHEEL_REV;}
    private static double toTps(double rpm){return rpm*TICKS_PER_FLYWHEEL_REV/60;}

    @Override public void stop(){
        if(flywheel!=null) {flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);flywheel.setPower(0);}
        if(transfer!=null) transfer.setPower(0);
        if(intake!=null) intake.setPower(0);
    }
}
