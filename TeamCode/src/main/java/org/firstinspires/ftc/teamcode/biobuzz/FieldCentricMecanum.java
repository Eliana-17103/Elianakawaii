package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * The FieldC drive: IMU field-centric mecanum, back treated as front, slow mode, strafe boost, deadzone.
 * Same motor directions and math as BioBuzzStarterBotTeleopFieldC.
 *
 * Construct AFTER Constants.create(hardwareMap) so these motor directions win over Pedro's (as in FieldC),
 * and call reassertZeroPower() after the first follower.update(): Pedro's idle stop() sets zero-power
 * behaviour once from its own config.
 */
public final class FieldCentricMecanum {
    private final DcMotor lf,lb,rf,rb;
    private final IMU imu;
    private boolean slow;
    private double lastHeading;

    public FieldCentricMecanum(HardwareMap hw){
        lf=hw.get(DcMotor.class,LEFT_FRONT);lb=hw.get(DcMotor.class,LEFT_BACK);
        rf=hw.get(DcMotor.class,RIGHT_FRONT);rb=hw.get(DcMotor.class,RIGHT_BACK);
        lf.setDirection(DcMotor.Direction.FORWARD);lb.setDirection(DcMotor.Direction.FORWARD);
        rf.setDirection(DcMotor.Direction.REVERSE);rb.setDirection(DcMotor.Direction.REVERSE);
        reassertZeroPower();
        imu=hw.get(IMU.class,IMU_NAME);
        imu.initialize(new IMU.Parameters(new com.qualcomm.hardware.rev.RevHubOrientationOnRobot(IMU_LOGO,IMU_USB)));
    }
    public void reassertZeroPower(){
        for(DcMotor m:new DcMotor[]{lf,lb,rf,rb})m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    public void resetHeading(){imu.resetYaw();}
    public void toggleSlow(){slow=!slow;}
    public boolean slow(){return slow;}
    public double speed(){return slow?SLOW_SPEED:NORMAL_SPEED;}
    /** IMU yaw (radians) read during the last drive() call. */
    public double imuHeading(){return lastHeading;}

    /**
     * @param rotationOverride null = driver rotation from rightX (FieldC: -right_stick_x);
     *                         otherwise this rotation input (aim assist), not scaled by slow mode
     */
    public void drive(double leftX,double leftY,double rightX,Double rotationOverride){
        lastHeading=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double[] p=mix(leftX,leftY,rightX,rotationOverride,lastHeading+DRIVE_HEADING_OFFSET,speed());
        lf.setPower(p[0]);lb.setPower(p[1]);rf.setPower(p[2]);rb.setPower(p[3]);
    }
    /** Pure FieldC math, returns {fl, bl, fr, br}. Rotation override is added after translation scaling. */
    public static double[] mix(double leftX,double leftY,double rightX,Double rotationOverride,double driveHeading,double speed){
        double y=-leftY,x=leftX*STRAFE_BOOST,rx=-rightX;
        if(Math.abs(y)<DEADZONE)y=0;
        if(Math.abs(x)<DEADZONE)x=0;
        if(Math.abs(rx)<DEADZONE)rx=0;
        double rotX=x*Math.cos(-driveHeading)-y*Math.sin(-driveHeading);
        double rotY=x*Math.sin(-driveHeading)+y*Math.cos(-driveHeading);
        double fl,bl,fr,br;
        if(rotationOverride==null){
            fl=rotY+rotX+rx;bl=rotY-rotX+rx;fr=rotY-rotX-rx;br=rotY+rotX-rx;
            double max=Math.max(1,Math.max(Math.max(Math.abs(fl),Math.abs(bl)),Math.max(Math.abs(fr),Math.abs(br))));
            double s=speed/max;
            return new double[]{fl*s,bl*s,fr*s,br*s};
        }
        double r=Double.isFinite(rotationOverride)?Math.max(-1,Math.min(1,rotationOverride)):0;
        double tx=rotX*speed,ty=rotY*speed;
        fl=ty+tx+r;bl=ty-tx+r;fr=ty-tx-r;br=ty+tx-r;
        double max=Math.max(1,Math.max(Math.max(Math.abs(fl),Math.abs(bl)),Math.max(Math.abs(fr),Math.abs(br))));
        return new double[]{fl/max,bl/max,fr/max,br/max};
    }
    /**
     * Robot-centric drive in PEDRO's robot frame (forward = Pedro +x = launcher heading, left = Pedro +y),
     * rotation as in drive(...)'s override (+ = counter-clockwise with AIM_TURN_SIGN applied by AimAssist).
     * No IMU, deadzone or slow mode: for closed-loop callers that steer from the Pedro pose.
     */
    public void drivePedroFrame(double forward,double left,double rotation){
        double[] p=mixPedroFrame(forward,left,rotation);
        lf.setPower(p[0]);lb.setPower(p[1]);rf.setPower(p[2]);rb.setPower(p[3]);
    }
    /**
     * Pure, returns {fl, bl, fr, br}. With these motor directions all-positive power drives Pedro-BACKWARD
     * (FieldC's back-as-front), so motor-forward = -forward and motor-right = Pedro left.
     */
    public static double[] mixPedroFrame(double forward,double left,double rotation){
        double ty=Double.isFinite(forward)?-forward:0,tx=Double.isFinite(left)?left:0;
        double r=Double.isFinite(rotation)?Math.max(-1,Math.min(1,rotation)):0;
        double fl=ty+tx+r,bl=ty-tx+r,fr=ty-tx-r,br=ty+tx-r;
        double max=Math.max(1,Math.max(Math.max(Math.abs(fl),Math.abs(bl)),Math.max(Math.abs(fr),Math.abs(br))));
        return new double[]{fl/max,bl/max,fr/max,br/max};
    }
    public void halt(){lf.setPower(0);lb.setPower(0);rf.setPower(0);rb.setPower(0);}
}
