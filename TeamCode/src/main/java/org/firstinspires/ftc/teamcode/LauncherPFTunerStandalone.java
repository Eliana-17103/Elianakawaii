package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Self-contained flywheel P + F tuner: no aimv3 / RobotConfig / biobuzz imports. SDK velocity PIDF with I = D = 0.
 * Everything below is live-editable in Panels except the hardware names.
 *
 * GAMEPAD 1
 *   A ........ spin on/off (at TARGET_TPS)
 *   Y ........ jump between TARGET_TPS and ALT_TPS (step response)
 *   B (hold) . full power, no PIDF: measures max ticks/s and suggests F = 32767 / max
 *   RT ....... run the transfer (feed balls to see dip and recovery)
 *
 * Tuning: 1) hold B a few seconds, copy the suggested F. 2) with P = 0, F alone should land near the target.
 * 3) raise P until the step / ball-dip recovery is fast without overshoot or oscillation.
 */
@Configurable
@TeleOp(name="Launcher P+F Tuner (standalone)",group="Tuning")
public final class LauncherPFTunerStandalone extends OpMode {
    // ---- hardware names (Robot Controller configuration) ----
    private static final String FLYWHEEL_NAME="launcher", TRANSFER_NAME="transfer", HOOD_NAME="hood";

    // ---- live in Panels ----
    public static double P=40, F=13.3;                       // current robot values
    public static double TARGET_TPS=1320, ALT_TPS=1000;      // encoder ticks per second
    public static double TICKS_PER_REV=28;                   // only for the RPM readout
    public static boolean FLYWHEEL_REVERSED=false;
    public static double TRANSFER_POWER=1;                   // +1 measured to feed forward; -1 feeds backwards
    /** Hood servo position 0..1 while tuning; NaN = don't touch the hood (or no hood servo configured). */
    public static double HOOD_POS=Double.NaN;

    private DcMotorEx flywheel;
    private DcMotor transfer;
    private Servo hood;
    private boolean spinning,useAlt,pa,py,reversedApplied;
    private double appliedP=Double.NaN,appliedF=Double.NaN,maxTps,peakOvershoot;

    @Override public void init(){
        telemetry=new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(),telemetry);
        flywheel=hardwareMap.get(DcMotorEx.class,FLYWHEEL_NAME);
        applyDirection();
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer=hardwareMap.tryGet(DcMotor.class,TRANSFER_NAME);
        hood=hardwareMap.tryGet(Servo.class,HOOD_NAME);
    }
    private void applyDirection(){
        flywheel.setDirection(FLYWHEEL_REVERSED?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
        reversedApplied=FLYWHEEL_REVERSED;
    }

    @Override public void loop(){
        if(gamepad1.a&&!pa){spinning=!spinning;peakOvershoot=0;}
        if(gamepad1.y&&!py){useAlt=!useAlt;peakOvershoot=0;}
        pa=gamepad1.a;py=gamepad1.y;
        if(FLYWHEEL_REVERSED!=reversedApplied)applyDirection();
        double target=useAlt?ALT_TPS:TARGET_TPS,tps=flywheel.getVelocity();

        if(gamepad1.b){ // open-loop max speed test
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setPower(1);
            maxTps=Math.max(maxTps,tps);
            appliedP=Double.NaN; // re-apply PIDF afterwards
        }else{
            if(flywheel.getMode()!=DcMotor.RunMode.RUN_USING_ENCODER)flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if(P!=appliedP||F!=appliedF){flywheel.setVelocityPIDFCoefficients(P,0,0,F);appliedP=P;appliedF=F;}
            if(spinning){flywheel.setVelocity(target);peakOvershoot=Math.max(peakOvershoot,tps-target);}
            else flywheel.setPower(0);
        }
        if(transfer!=null)transfer.setPower(gamepad1.right_trigger>.5?Math.max(-1,Math.min(1,TRANSFER_POWER)):0);
        if(hood!=null&&Double.isFinite(HOOD_POS))hood.setPosition(Math.max(0,Math.min(1,HOOD_POS)));

        telemetry.addData("Mode",gamepad1.b?"FULL POWER (max test)":spinning?"spinning":"off");
        telemetry.addData("Target tps",target);
        telemetry.addData("Actual tps",tps);
        telemetry.addData("Error tps",spinning?target-tps:0);
        telemetry.addData("Peak overshoot tps",peakOvershoot);
        telemetry.addData("Actual RPM","%.0f",tps*60/TICKS_PER_REV);
        telemetry.addData("P / F",P+" / "+F);
        telemetry.addData("Max tps (hold B)",maxTps);
        telemetry.addData("Suggested F",maxTps>0?String.format("%.2f",32767/maxTps):"hold B to measure");
        telemetry.addData("Transfer",transfer==null?"not found ("+TRANSFER_NAME+")":"RT to feed");
        telemetry.addData("Hood",hood==null?"not found ("+HOOD_NAME+")":Double.isFinite(HOOD_POS)?"pos "+HOOD_POS:"untouched");
        telemetry.update();
    }

    @Override public void stop(){
        if(flywheel!=null){flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);flywheel.setPower(0);}
        if(transfer!=null)transfer.setPower(0);
    }
}
