package org.firstinspires.ftc.teamcode.aimv3;
import com.qualcomm.robotcore.hardware.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
/** One hardware owner. SDK velocity PIDF; measured hood mapping and gated finite-duration feeder pulse. */
public final class LauncherController {
    private final LaunchTable hoodMap;
    private final DcMotorEx flywheel;private final Servo hood;private final DcMotor feeder;
    private double rpm=0,hoodDeg=Double.NaN;private long inTol=0,hoodChanged=0,feedUntil=0,recoveryUntil=0;
    private boolean ready=false;
    public LauncherController(HardwareMap hw){
        flywheel=hw.get(DcMotorEx.class,FLYWHEEL);hood=HOOD_FIXED_HARDWARE?null:hw.get(Servo.class,HOOD);
        feeder=hw.get(DcMotor.class,FEEDER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if(SHOOTER_VERIFIED&&(!Double.isFinite(TICKS_PER_FLYWHEEL_REV)||TICKS_PER_FLYWHEEL_REV<=0||!Double.isFinite(KP)||!Double.isFinite(KI)||!Double.isFinite(KD)||!Double.isFinite(KF)||(KP==0&&KF==0)))throw new IllegalArgumentException("Set measured encoder ratio and tuned PIDF first");
        if(SHOOTER_VERIFIED&&hood!=null){
            for(double p:HOOD_MAP_SERVO)if(!Double.isFinite(p)||p<0||p>1)throw new IllegalArgumentException("hood map servo bounds");
            hoodMap=new LaunchTable(HOOD_MAP_DEG,HOOD_MAP_SERVO).useLinear();
            if(!hoodMap.inRange(HOOD_MIN)||!hoodMap.inRange(HOOD_MAX))throw new IllegalArgumentException("hood map must cover mechanical range");
        }else hoodMap=null;
        if(SHOOTER_VERIFIED)flywheel.setVelocityPIDFCoefficients(KP,KI,KD,KF);
        stop();
    }
    public double measuredRpm(){return flywheel.getVelocity()*60/TICKS_PER_FLYWHEEL_REV;}
    public double targetRpm(){return rpm;}
    public double targetHood(){return hoodDeg;}
    public boolean ready(){return ready;}
    public void update(ShotSolver.Solution s,boolean allowSpin,boolean aimReady,boolean request,long now){
        if(!allowSpin||!SHOOTER_VERIFIED||s==null||!s.valid||(hood==null&&Math.abs(s.hood-FIXED_HOOD_DEG)>.01)){stop();return;}
        if(Math.abs(rpm-s.rpm)>15){rpm=s.rpm;inTol=0;}
        if(!Double.isFinite(hoodDeg)||Math.abs(s.hood-hoodDeg)>.3){
            hoodDeg=s.hood;hoodChanged=now;inTol=0;
            if(hood!=null)hood.setPosition(hoodMap.get(hoodDeg));
        }
        flywheel.setVelocity(rpm*TICKS_PER_FLYWHEEL_REV/60);
        if(!Double.isFinite(measuredRpm())||Math.abs(measuredRpm()-rpm)>RPM_TOL)inTol=0;else if(inTol==0)inTol=now;
        ready=inTol!=0&&now-inTol>=READY_S*1e9&&now-hoodChanged>=HOOD_SETTLE_S*1e9&&now>=recoveryUntil&&now>=feedUntil;
        // Abort pulse if aim or the operator request is lost. Timing must be measured on the actual feeder.
        if(feedUntil>now&&FEEDER_VERIFIED&&aimReady&&request){feeder.setPower(FEED_POWER);return;}
        if(feedUntil>now)feedUntil=0;
        feeder.setPower(0);
        if(request&&ready&&aimReady&&FEEDER_VERIFIED){feedUntil=now+(long)(FEED_PULSE_S*1e9);recoveryUntil=feedUntil+(long)(RECOVERY_S*1e9);inTol=0;ready=false;feeder.setPower(FEED_POWER);}
    }
    public void stop(){flywheel.setVelocity(0);feeder.setPower(0);rpm=0;hoodDeg=Double.NaN;inTol=0;feedUntil=0;ready=false;}
}
