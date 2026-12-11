package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge;
import org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig;

/**
 * Find servo start / end positions on the fly, for the hood and the flower.
 *
 * GAMEPAD 1
 *   X ................ select servo (hood / flower)
 *   D-pad up / down .. position +/- STEP (hold LB for FINE_STEP); hold to repeat
 *   A ................ save current position as START      B ...... save as END
 *   Y ................ jump between saved START and END (test the motion)
 *
 * A servo does not move until you first press D-pad or Y with it selected; it then starts from its *_INIT value.
 * Copy the results into config: flower degrees -> TeleOpConfig FLOWER_UP_DEG / FLOWER_DOWN_DEG (position x FLOWER_RANGE_DEG);
 * hood travel limits -> RobotConfig HOOD_SERVO_TOP / HOOD_SERVO_BOTTOM (aimv3 uses raw hood servo positions, no degree map).
 */
@Configurable
@TeleOp(name="Servo Zeroer (hood + flower)",group="Tuning")
public final class ServoZeroer extends OpMode {
    /** Live in Panels. Positions are 0..1. */
    public static double STEP=.01, FINE_STEP=.001, HOOD_INIT=.5, FLOWER_INIT=.5; // hood is always kept inside RobotConfig HOOD_SERVO_TOP..BOTTOM
    /** Hold-to-repeat: delay before repeating, then seconds between steps. */
    public static double REPEAT_DELAY_S=.4, REPEAT_EVERY_S=.06;

    private static final class Tuned {
        final String label,name;final Servo servo;final double degPerUnit;final boolean hood;
        double pos,start=Double.NaN,end=Double.NaN;boolean active,atEnd;
        Tuned(String label,String name,Servo servo,double init,double degPerUnit,boolean hood){
            this.label=label;this.name=name;this.servo=servo;this.degPerUnit=degPerUnit;this.hood=hood;pos=limit(init);
        }
        /** Hood: RobotConfig travel limits. Others: 0..1. */
        double limit(double p){
            if(hood){double c=RobotConfig.clampHoodServo(p);return Double.isFinite(c)?c:RobotConfig.HOOD_SERVO_BOTTOM;}
            return clamp01(p);
        }
        void apply(){if(servo!=null&&active)servo.setPosition(limit(pos));}
        String fmt(double p){
            if(!Double.isFinite(p))return "not set";
            return Double.isFinite(degPerUnit)?String.format("%.3f (%.1f deg)",p,p*degPerUnit):String.format("%.3f",p);
        }
    }

    private Tuned[] servos;
    private int selected;
    private boolean px,pa,pb,py;
    private long heldSince,lastRepeat;

    @Override public void init(){
        telemetry=PanelsTelemetryBridge.withPanels(telemetry);
        servos=new Tuned[]{
                new Tuned("Hood",RobotConfig.HOOD,hardwareMap.tryGet(Servo.class,RobotConfig.HOOD),HOOD_INIT,Double.NaN,true),
                new Tuned("Flower",TeleOpConfig.FLOWER,hardwareMap.tryGet(Servo.class,TeleOpConfig.FLOWER),FLOWER_INIT,TeleOpConfig.Tuning.FLOWER_RANGE_DEG,false)};
    }

    @Override public void init_loop(){
        telemetry.addLine("Servos stay still until you press D-pad or Y in RUN.");
        for(Tuned t:servos)telemetry.addData(t.label+" ("+t.name+")",t.servo==null?"NOT FOUND in configuration":"found");
        telemetry.update();
    }

    @Override public void loop(){
        long now=System.nanoTime();
        if(gamepad1.x&&!px)selected=(selected+1)%servos.length;
        Tuned s=servos[selected];

        // D-pad with hold-to-repeat
        int dir=gamepad1.dpad_up?1:gamepad1.dpad_down?-1:0;
        if(dir==0)heldSince=0;
        else{
            boolean step=false;
            if(heldSince==0){heldSince=now;lastRepeat=now;step=true;}
            else if((now-heldSince)*1e-9>REPEAT_DELAY_S&&(now-lastRepeat)*1e-9>REPEAT_EVERY_S){lastRepeat=now;step=true;}
            if(step){
                if(s.active)s.pos=s.limit(s.pos+dir*(gamepad1.left_bumper?FINE_STEP:STEP));
                s.active=true; // first press only enables the servo at its INIT position
            }
        }
        if(gamepad1.a&&!pa)s.start=s.pos;
        if(gamepad1.b&&!pb)s.end=s.pos;
        if(gamepad1.y&&!py&&Double.isFinite(s.start)&&Double.isFinite(s.end)){
            s.atEnd=!s.atEnd;s.pos=s.atEnd?s.end:s.start;s.active=true;
        }
        px=gamepad1.x;pa=gamepad1.a;pb=gamepad1.b;py=gamepad1.y;
        for(Tuned t:servos)t.apply();

        telemetry.addData("Selected (X)",s.label+" ("+s.name+")"+(s.servo==null?"  NOT FOUND":""));
        telemetry.addData("Position",s.active?s.fmt(s.pos):"idle (press D-pad to enable at "+s.fmt(s.pos)+")");
        telemetry.addData("START (A)",s.fmt(s.start));
        telemetry.addData("END (B)",s.fmt(s.end));
        telemetry.addData("Y test",Double.isFinite(s.start)&&Double.isFinite(s.end)?(s.atEnd?"at END":"at START"):"save START and END first");
        telemetry.addData("Step",(gamepad1.left_bumper?"FINE ":"")+(gamepad1.left_bumper?FINE_STEP:STEP));
        if(s.hood)telemetry.addData("Hood limits","top %.3f / bottom %.3f",RobotConfig.HOOD_SERVO_TOP,RobotConfig.HOOD_SERVO_BOTTOM);
        telemetry.addLine("---- all servos ----");
        for(Tuned t:servos)telemetry.addData(t.label,"pos "+(t.active?t.fmt(t.pos):"idle")+" | start "+t.fmt(t.start)+" | end "+t.fmt(t.end));
        telemetry.update();
    }

    private static double clamp01(double v){return Math.max(0,Math.min(1,v));}
}
