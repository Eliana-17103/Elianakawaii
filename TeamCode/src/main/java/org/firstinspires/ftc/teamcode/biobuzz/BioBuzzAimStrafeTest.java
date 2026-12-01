package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Aim-while-moving test with NO gamepad. After START (+ AIM_TEST_DELAY_S) the robot turns to face the target,
 * then, keeping the aim lock the whole time, drives (robot frame at the moment aim first settles, AIM_MOVE_STEP_IN = 2 ft):
 *   1. strafe LEFT 2 ft   2. strafe RIGHT 4 ft (net 2 ft right)   3. FORWARD 2 ft   4. BACK 4 ft (net 2 ft back)
 * then holds position and aim until STOP or AIM_MOVE_MAX_S.
 *
 * Aim: same code path as BioBuzzAimTest / BioBuzzTeleOp (ShotPipeline -> AimAssist).
 * Sequencing: Ivy commands (Scheduler / Groups.sequential). Translation: a P controller on the Pedro pose toward
 * field-fixed waypoints, mixed with the aim rotation in FieldCentricMecanum.drivePedroFrame. Pedro's path follower is
 * not used: it would own the heading and fight the aim lock (and FieldCentricMecanum overrides Pedro's motor directions).
 *
 * Needs ~4 ft clear in every direction: waypoints within AIM_MOVE_FIELD_MARGIN_IN of a wall refuse to run, so the
 * Auto start (against the wall) will usually be refused; set TeleOpConfig AIM_TEST_X / _Y / _HEADING_DEG to a clear spot.
 * Safety stops: aim fault (flip AIM_TURN_SIGN), wrong-way translation (flip AIM_MOVE_FORWARD_SIGN / _LEFT_SIGN),
 * leg / aim / total timeouts, aim heading lost. STOP in Panels or the power switch ends it.
 */
@TeleOp(name="BioBuzz Aim + Strafe Test (no gamepad)",group="Test")
public final class BioBuzzAimStrafeTest extends OpMode {
    private static final String[] LEG_NAMES={"strafe LEFT 2 ft","strafe RIGHT 4 ft","FORWARD 2 ft","BACK 4 ft"};
    /** Leg displacements in {forward, left} multiples of AIM_MOVE_STEP_IN. */
    private static final double[][] LEGS={{0,1},{0,-2},{1,0},{-2,0}};

    private Follower follower;
    private PedroDrive pedro;
    private FieldCentricMecanum drive;
    private AimAssist aim;
    private HiveTargetTracker tracker;
    private final ShotPipeline pipeline=new ShotPipeline();
    private ShotSolver.State raw; private long sampledAt,startedAt;
    private Pose saved; private String poseSource;
    private Command mission;

    // ---- shared state between the loop and the Ivy commands ----
    private boolean aimOn,stopped;
    private String phase="waiting";
    private long aimSettledSince,phaseStart,legSettledSince;
    private final double[][] waypoints=new double[LEGS.length][];
    private int leg=-1;                       // waypoint being driven to / held; -1 = no translation
    private double legStartDist,lastDist=Double.NaN;
    private Double lastTargetHeading; private double lastFwd,lastLeft;

    @Override public void init(){
        telemetry=PanelsTelemetryBridge.withPanels(telemetry);
        Scheduler.reset();
        follower=Constants.create(hardwareMap);
        saved=PoseStorage.take();
        pedro=new PedroDrive(follower,Constants.foresightConfig);
        aim=new AimAssist(follower,Constants.foresightConfig);
        drive=new FieldCentricMecanum(hardwareMap); // after Constants.create(), as in BioBuzzTeleOp
    }
    /** Same order as BioBuzzAimTest: AIM_TEST_X/Y/HEADING if all set, else the Auto handoff, else this alliance's Auto start. */
    private Pose chooseStartPose(){
        if(Double.isFinite(AIM_TEST_X)&&Double.isFinite(AIM_TEST_Y)&&Double.isFinite(AIM_TEST_HEADING_DEG)){
            poseSource="AIM_TEST_X/Y/HEADING";return new Pose(AIM_TEST_X,AIM_TEST_Y,Math.toRadians(AIM_TEST_HEADING_DEG));
        }
        if(saved!=null){poseSource="Auto handoff";return saved;}
        boolean red=(RobotConfig.Tuning.ALLIANCE==Alliance.RED);
        double[] p=TeleOpConfig.allianceStart(red);
        poseSource=(red?"RED":"BLUE")+" Auto start (place the robot there)";
        return new Pose(p[0],p[1],p[2]);
    }
    @Override public void init_loop(){
        telemetry.addData("Alliance / start cell",RobotConfig.Tuning.ALLIANCE+" / "+RobotConfig.Tuning.START_CELL);
        Pose preview=chooseStartPose();
        telemetry.addData("Pose at START","%.1f, %.1f, %.0f deg",preview.x(),preview.y(),Math.toDegrees(preview.heading()));
        telemetry.addData("Pose source",poseSource);
        telemetry.addData("Aim valid",aimValid());
        telemetry.addLine("START: aim, then left 2 ft, right 4 ft, forward 2 ft, back 4 ft (aim held). Needs ~4 ft clear all round.");
        telemetry.update();
    }

    @Override public void start(){
        latchMatch();
        follower.setPose(chooseStartPose());
        tracker=new HiveTargetTracker();
        samplePose();drive.reassertZeroPower();
        startedAt=System.nanoTime();
        Command[] steps=new Command[LEGS.length+4];
        int i=0;
        steps[i++]=Commands.waitMs(AIM_TEST_DELAY_S*1000);
        steps[i++]=waitForAimLock();
        steps[i++]=Commands.instant(this::planWaypoints);
        for(int k=0;k<LEGS.length;k++)steps[i++]=driveLeg(k);
        steps[i]=Commands.instant(()->phase="DONE: holding final position and aim");
        mission=Groups.sequential(steps);
        Scheduler.schedule(mission);
    }
    private void samplePose(){pedro.update();sampledAt=System.nanoTime();raw=pedro.state();}

    // ===================== Ivy commands =====================
    /** Turns aim on and finishes once within 1 deg for 0.5 s. */
    private Command waitForAimLock(){
        return Command.build()
                .setStart(()->{aimOn=true;aim.reset(System.nanoTime());phaseStart=System.nanoTime();aimSettledSince=0;phase="aiming (first lock)";})
                .setDone(()->{
                    if(stopped)return true;
                    long now=System.nanoTime();
                    if(aimSettledSince!=0&&now-aimSettledSince>500_000_000L)return true;
                    if((now-phaseStart)*1e-9>AIM_MOVE_AIM_TIMEOUT_S)halt("no aim lock within AIM_MOVE_AIM_TIMEOUT_S");
                    return stopped;
                });
    }
    /** Fixes all waypoints in the field, using the robot frame right after the aim lock. Refuses any near a wall. */
    private void planWaypoints(){
        if(stopped)return;
        double h=raw.h,cx=raw.p.x,cy=raw.p.y,step=AIM_MOVE_STEP_IN,lo=AIM_MOVE_FIELD_MARGIN_IN,hi=2*FIELD_CENTER-AIM_MOVE_FIELD_MARGIN_IN;
        double fx=Math.cos(h),fy=Math.sin(h),lx=-Math.sin(h),ly=Math.cos(h);
        for(int k=0;k<LEGS.length;k++){
            cx+=step*(LEGS[k][0]*fx+LEGS[k][1]*lx);
            cy+=step*(LEGS[k][0]*fy+LEGS[k][1]*ly);
            if(cx<lo||cx>hi||cy<lo||cy>hi){
                halt(String.format("%s would end at (%.1f, %.1f), within AIM_MOVE_FIELD_MARGIN_IN of a wall: set AIM_TEST_X/Y to a clear spot",LEG_NAMES[k],cx,cy));
                return;
            }
            waypoints[k]=new double[]{cx,cy};
        }
    }
    /** Drives to waypoint k (aim keeps running); finishes after AIM_MOVE_SETTLE_S within AIM_MOVE_TOL_IN. The robot then holds it. */
    private Command driveLeg(int k){
        return Command.build()
                .setStart(()->{
                    if(stopped)return;
                    leg=k;phase="leg "+(k+1)+"/"+LEGS.length+": "+LEG_NAMES[k];
                    phaseStart=System.nanoTime();legSettledSince=0;
                    legStartDist=distanceTo(k);lastDist=legStartDist;
                })
                .setDone(()->{
                    if(stopped)return true;
                    long now=System.nanoTime();
                    if(legSettledSince!=0&&(now-legSettledSince)*1e-9>AIM_MOVE_SETTLE_S)return true;
                    if((now-phaseStart)*1e-9>AIM_MOVE_LEG_TIMEOUT_S)halt(LEG_NAMES[k]+" did not finish within AIM_MOVE_LEG_TIMEOUT_S");
                    return stopped;
                });
    }

    // ===================== loop =====================
    @Override public void loop(){
        long now=System.nanoTime();
        samplePose();
        if(!stopped&&(now-startedAt)*1e-9>AIM_MOVE_MAX_S)halt("AIM_MOVE_MAX_S reached");

        Double rotation=aimOn&&!stopped?aimRotation(now):null;
        if(!stopped)Scheduler.execute();       // mission: phase changes, leg targets, done checks
        double[] t=!stopped&&rotation!=null?translation(now):new double[]{0,0};
        lastFwd=t[0];lastLeft=t[1];

        if(stopped||rotation==null)drive.halt();
        else drive.drivePedroFrame(t[0],t[1],rotation);
        telemetry(now);
    }
    /** Aim rotation (capped at AIM_TEST_MAX_TURN), or null with the test stopped if aim is lost or faulted. */
    private Double aimRotation(long now){
        ShotPipeline.Result r=pipeline.update(raw,raw,sampledAt,now,true,false,tracker,null,Calibration.Ball.POLLEN,false,true,true,false,true);
        Double target=r.heading();
        lastTargetHeading=target;
        if(target==null){halt("aim heading lost: "+r.gate);return null;}
        double rot=aim.rotation(target,now);
        if(aim.fault()!=null){halt(aim.fault());return null;}
        if(Math.abs(aim.lastErrorRad())>=Math.toRadians(1))aimSettledSince=0;else if(aimSettledSince==0)aimSettledSince=now;
        return Math.max(-AIM_TEST_MAX_TURN,Math.min(AIM_TEST_MAX_TURN,rot));
    }
    /** {forward, left} in Pedro's robot frame toward the current waypoint; zero when none or within tolerance. */
    private double[] translation(long now){
        if(leg<0||waypoints[leg]==null)return new double[]{0,0};
        double ex=waypoints[leg][0]-raw.p.x,ey=waypoints[leg][1]-raw.p.y,dist=Math.hypot(ex,ey);
        lastDist=dist;
        if(dist>legStartDist+AIM_MOVE_WRONG_WAY_IN){
            halt(String.format("moving AWAY from the waypoint (%.1f in from it vs %.1f at the start): flip AIM_MOVE_%s_SIGN",
                    dist,legStartDist,LEGS[leg][0]!=0?"FORWARD":"LEFT"));
            return new double[]{0,0};
        }
        if(dist<=AIM_MOVE_TOL_IN){if(legSettledSince==0)legSettledSince=now;return new double[]{0,0};}
        legSettledSince=0;
        double power=Math.max(AIM_MOVE_MIN_POWER,Math.min(AIM_MOVE_MAX_POWER,AIM_MOVE_KP*dist));
        double vx=ex/dist*power,vy=ey/dist*power,h=raw.h;
        double fwd=vx*Math.cos(h)+vy*Math.sin(h),left=-vx*Math.sin(h)+vy*Math.cos(h);
        return new double[]{fwd*AIM_MOVE_FORWARD_SIGN,left*AIM_MOVE_LEFT_SIGN};
    }
    private double distanceTo(int k){
        return waypoints[k]==null?0:Math.hypot(waypoints[k][0]-raw.p.x,waypoints[k][1]-raw.p.y);
    }
    /** Stops everything (motors this loop, mission cancelled); first reason wins. */
    private void halt(String reason){
        if(stopped)return;
        stopped=true;phase="STOPPED: "+reason;leg=-1;
        if(mission!=null&&mission.isScheduled())Scheduler.cancel(mission);
        if(drive!=null)drive.halt();
    }

    private void telemetry(long now){
        telemetry.addData("Phase",phase);
        telemetry.addData("Elapsed","%.1f s",(now-startedAt)*1e-9);
        telemetry.addData("Pose x / y / heading","%.1f / %.1f / %.1f deg",raw.p.x,raw.p.y,Math.toDegrees(raw.h));
        if(leg>=0&&waypoints[leg]!=null){
            telemetry.addData("Waypoint","%.1f, %.1f (%.1f in away)",waypoints[leg][0],waypoints[leg][1],lastDist);
            telemetry.addData("Drive forward / left","%.2f / %.2f",lastFwd,lastLeft);
        }
        if(aimOn){
            if(lastTargetHeading!=null)telemetry.addData("Target heading","%.1f deg",Math.toDegrees(lastTargetHeading));
            telemetry.addData("Heading error / turn","%.1f deg / %.2f",Math.toDegrees(aim.lastErrorRad()),aim.lastTurn());
            telemetry.addData("Turn sign",aim.signProven()?"confirmed (reached target)":"not yet confirmed");
        }
        telemetry.addData("Pose source",poseSource);
        telemetry.update();
    }
    @Override public void stop(){
        Scheduler.reset();
        if(drive!=null)drive.halt();
        if(follower!=null)follower.stop();
    }
}
