package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Self-contained flywheel P + F tuner: no aimv3 / RobotConfig / biobuzz imports. SDK velocity PIDF with I = D = 0.
 * Everything below is live-editable in Panels except the hardware names.
 *
 * GAMEPAD 1
 * Speeds are flywheel MOTOR RPM. P and F stay in the hub's own units (they act on ticks/s internally).
 *   A ........ spin on/off (at TARGET_RPM)
 *   Y ........ jump between TARGET_RPM and ALT_RPM (step response)
 *   B (hold) . full power, no PIDF: measures max speed and suggests F = 32767 / max ticks/s
 *   RT ....... run the transfer + intake assist (feed balls to see dip and recovery)
 *   D-pad up / down .. hood up / down by HOOD_STEP (hold LB for HOOD_FINE_STEP); hold to repeat.
 *                      First press starts the hood at its bottom (.480). Always kept within .030 .. .480.
 *
 * Tuning: 1) hold B a few seconds, copy the suggested F. 2) with P = 0, F alone should land near the target.
 * 3) raise P until the step / ball-dip recovery is fast without overshoot or oscillation.
 */
@Configurable
@TeleOp(name="Launcher P+F Tuner (standalone)",group="Tuning")
public final class LauncherPFTunerStandalone extends OpMode {
    // ---- hardware names (Robot Controller configuration) ----
    private static final String FLYWHEEL_NAME="launcher", TRANSFER_NAME="transfer", HOOD_NAME="hood", INTAKE_NAME="intake";
    /** Hood servo travel limits (same as RobotConfig HOOD_SERVO_TOP / _BOTTOM); HOOD_POS is always clamped into them. */
    private static final double HOOD_TOP_POS=.030, HOOD_BOTTOM_POS=.480;

    // ---- live in Panels ----
    public static double P=200, F=15.02;                     // keep in sync with RobotConfig KP / KF
    /** Same as RobotConfig VOLTAGE_COMP_F / NOMINAL_VOLTAGE (off): when on, F means "F at NOMINAL_VOLTAGE" and the hub gets F * NOMINAL_VOLTAGE / battery. */
    public static boolean VOLTAGE_COMP_F=false;
    public static double NOMINAL_VOLTAGE=12, F_UPDATE_FRACTION=.03;
    public static double TARGET_RPM=2830, ALT_RPM=2140;      // flywheel motor RPM (was 1320 / 1000 ticks/s)
    public static double TICKS_PER_REV=28;                   // encoder ticks per motor rev: converts RPM <-> the hub's ticks/s
    public static boolean FLYWHEEL_REVERSED=true;            // measured 2026-12-09: false spun the flywheel backwards. Keep in sync with RobotConfig.FLYWHEEL_REVERSED
    public static double TRANSFER_POWER=1;                   // +1 measured to feed forward; -1 feeds backwards
    public static double INTAKE_ASSIST_POWER=-.5;            // intake motor while the transfer runs (negative = in, as in the TeleOp)
    /** Hood servo position while tuning, clamped to .030 (top) .. .480 (bottom); NaN = don't touch the hood. */
    public static double HOOD_POS=Double.NaN;
    public static double HOOD_STEP=.01, HOOD_FINE_STEP=.001;
    /** Hold-to-repeat for the D-pad: delay before repeating, then seconds between steps. */
    public static double REPEAT_DELAY_S=.4, REPEAT_EVERY_S=.06;

    private DcMotorEx flywheel;
    private DcMotor transfer,intake;
    private Servo hood;
    private boolean spinning,useAlt,pa,py,reversedApplied;
    private double appliedP=Double.NaN,appliedRawF=Double.NaN,appliedF=Double.NaN,maxRpm,maxRpmVoltage=Double.NaN,peakOvershoot;
    private double voltage=Double.NaN;private long lastVoltageNs;
    private long dpadHeldSince,lastRepeat;
    // Diagnostic: speed computed here from encoder position changes, independent of the hub's getVelocity().
    private long windowStartNs;private int windowStartPos;private double positionRpm;

    @Override public void init(){
        telemetry=new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(),telemetry);
        flywheel=hardwareMap.get(DcMotorEx.class,FLYWHEEL_NAME);
        applyDirection();
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer=hardwareMap.tryGet(DcMotor.class,TRANSFER_NAME);
        intake=hardwareMap.tryGet(DcMotor.class,INTAKE_NAME);
        hood=hardwareMap.tryGet(Servo.class,HOOD_NAME);
    }
    private void applyDirection(){
        flywheel.setDirection(FLYWHEEL_REVERSED?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
        reversedApplied=FLYWHEEL_REVERSED;
    }

    @Override public void loop(){
        if(gamepad1.a&&!pa) {spinning=!spinning;peakOvershoot=0;}
        if(gamepad1.y&&!py) {useAlt=!useAlt;peakOvershoot=0;}
        pa=gamepad1.a;py=gamepad1.y;
        if(FLYWHEEL_REVERSED!=reversedApplied)applyDirection();
        double target=useAlt?ALT_RPM:TARGET_RPM,rpm=toRpm(flywheel.getVelocity());
        long nowNs=System.nanoTime();int pos=flywheel.getCurrentPosition();
        if(windowStartNs==0){windowStartNs=nowNs;windowStartPos=pos;}
        else if(nowNs-windowStartNs>=100_000_000L){ // 0.1 s window
            positionRpm=toRpm((pos-windowStartPos)/((nowNs-windowStartNs)*1e-9));
            windowStartNs=nowNs;windowStartPos=pos;
            // Diagnostic log (adb logcat -s PFTuner), 10 Hz: what the hub reports vs what the encoder count says.
            Log.i("PFTuner",String.format(java.util.Locale.US,"mode=%s target=%.0f hubRpm=%.0f posRpm=%.0f pos=%d power=%.2f runMode=%s",
                    gamepad1.b?"FULL":spinning?"PIDF":"OFF",target,rpm,positionRpm,pos,flywheel.getPower(),flywheel.getMode()));
        }

        if(nowNs-lastVoltageNs>=200_000_000L){lastVoltageNs=nowNs;voltage=readVoltage();} // 5 Hz
        boolean comp=VOLTAGE_COMP_F&&Double.isFinite(voltage)&&voltage>6;
        if(gamepad1.b){ // open-loop max speed test
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setPower(1); // direction comes from FLYWHEEL_REVERSED, so all modes agree
            if(Math.abs(rpm)>maxRpm){maxRpm=Math.abs(rpm);maxRpmVoltage=voltage;}
            appliedP=Double.NaN; // re-apply PIDF afterwards
        }else{
            if(flywheel.getMode()!=DcMotor.RunMode.RUN_USING_ENCODER)flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            double effF=comp?F*NOMINAL_VOLTAGE/voltage:F;
            // Re-apply on any P/F edit; voltage-driven F drift only past F_UPDATE_FRACTION (same rule as LauncherController).
            if(P!=appliedP||F!=appliedRawF||!Double.isFinite(appliedF)
                    ||Math.abs(effF-appliedF)>Math.max(1e-9,F_UPDATE_FRACTION*Math.abs(appliedF))){
                flywheel.setVelocityPIDFCoefficients(P,0,0,effF);appliedP=P;appliedRawF=F;appliedF=effF;
            }
            if(spinning){flywheel.setVelocity(toTps(target));peakOvershoot=Math.max(peakOvershoot,rpm-target);}
            else flywheel.setPower(0);
        }
        boolean feeding=gamepad1.right_trigger>.5;
        if(transfer!=null)transfer.setPower(feeding?Math.max(-1,Math.min(1,TRANSFER_POWER)):0);
        if(intake!=null)intake.setPower(feeding?Math.max(-1,Math.min(1,INTAKE_ASSIST_POWER)):0);
        adjustHood(System.nanoTime());
        if(Double.isFinite(HOOD_POS))HOOD_POS=Math.max(HOOD_TOP_POS,Math.min(HOOD_BOTTOM_POS,HOOD_POS)); // Panels shows the limited value
        if(hood!=null&&Double.isFinite(HOOD_POS))hood.setPosition(HOOD_POS);

        telemetry.addData("Mode",gamepad1.b?"FULL POWER (max test)":spinning?"spinning":"off");
        telemetry.addData("Target RPM",target);
        telemetry.addData("Actual RPM",rpm);
        telemetry.addData("Position RPM",positionRpm);   // should track Actual RPM; if not, the hub's velocity reading is wrong
        telemetry.addData("Encoder position",pos);       // should climb fast while spinning; if frozen, check the encoder cable/port
        telemetry.addData("Error RPM",spinning?target-rpm:0);
        telemetry.addData("Peak overshoot RPM",peakOvershoot);
        telemetry.addData("P / F",P+" / "+F);
        telemetry.addData("Battery V",voltage);
        telemetry.addData("F sent to hub",String.format("%.2f (voltage comp %s)",appliedF,VOLTAGE_COMP_F?"on":"off"));
        telemetry.addData("Max RPM (hold B)",maxRpm);
        telemetry.addData("Suggested F",maxRpm>0?suggestedF():"hold B to measure");
        telemetry.addData("Transfer",transfer==null?"not found ("+TRANSFER_NAME+")":"RT to feed");
        telemetry.addData("Intake assist",intake==null?"not found ("+INTAKE_NAME+")":"with RT at "+INTAKE_ASSIST_POWER);
        telemetry.addData("Hood",hood==null?"not found ("+HOOD_NAME+")":Double.isFinite(HOOD_POS)
                ?String.format("pos %.3f (top %.3f, bottom %.3f)",HOOD_POS,HOOD_TOP_POS,HOOD_BOTTOM_POS):"untouched (D-pad to move)");
        telemetry.update();
    }

    /** Raw F = 32767 / max ticks/s; with voltage comp on it is rescaled to NOMINAL_VOLTAGE using the battery at the max reading. */
    private String suggestedF(){
        double raw=32767/toTps(maxRpm);
        if(!VOLTAGE_COMP_F||!(maxRpmVoltage>6))return String.format("%.2f",raw);
        return String.format("%.2f (at %.0f V; raw %.2f at %.2f V)",raw*maxRpmVoltage/NOMINAL_VOLTAGE,NOMINAL_VOLTAGE,raw,maxRpmVoltage);
    }

    private double readVoltage(){
        double v=Double.POSITIVE_INFINITY;
        for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(x>0)v=Math.min(v,x);}
        return Double.isFinite(v)?v:Double.NaN;
    }

    /** The hub's velocity control and getVelocity() work in encoder ticks/s; everything shown and set here is RPM. */
    private static double toRpm(double tps){return tps*60/TICKS_PER_REV;}
    private static double toTps(double rpm){return rpm*TICKS_PER_REV/60;}

    /** D-pad up = hood up = LOWER servo number (top .030); down = toward bottom (.480). Hold to repeat. */
    private void adjustHood(long now){
        int dir=gamepad1.dpad_up?-1:gamepad1.dpad_down?1:0;
        if(dir==0){dpadHeldSince=0;return;}
        boolean step=false;
        if(dpadHeldSince==0){dpadHeldSince=now;lastRepeat=now;step=true;}
        else if((now-dpadHeldSince)*1e-9>REPEAT_DELAY_S&&(now-lastRepeat)*1e-9>REPEAT_EVERY_S){lastRepeat=now;step=true;}
        if(!step)return;
        if(!Double.isFinite(HOOD_POS))HOOD_POS=HOOD_BOTTOM_POS; // first press: start from the bottom stop
        else HOOD_POS+=dir*(gamepad1.left_bumper?HOOD_FINE_STEP:HOOD_STEP);
    }

    @Override public void stop(){
        if(flywheel!=null){flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);flywheel.setPower(0);}
        if(transfer!=null)transfer.setPower(0);
        if(intake!=null)intake.setPower(0);
    }
}
