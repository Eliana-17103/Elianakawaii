package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
import java.util.List;
import java.util.Collections;

@TeleOp(name="TeleOp1_5 V3",group="TeleOp")
public final class TeleOp1_5V3 extends OpMode {
    private PedroDrive drive;
    private LauncherController launcher;
    private String launcherError;
    private VisionSource camera;
    private HiveTargetTracker tracker;
    private final ShotPipeline pipeline=new ShotPipeline();
    private final PoseHistory history=new PoseHistory();
    private final RobotMotion motion=new RobotMotion();
    private Calibration.Mode mode, requestedMode;
    private Calibration.Ball ball=Calibration.Ball.POLLEN, requestedBall=ball;
    private FireMode fire=FireMode.PRECISION, requestedFire=fire;
    private Calibration profile;
    private boolean sotm,active,poseConfirmed,aimOnly,requestedSotm;
    private int volley;
    private boolean px,py,plb,prb,pu,pd,pleft,pright,pb,prs;
    private Command shooting;
    private ShotSolver.State raw;
    private long sampledAt,lastLoop,lastTelemetry,lastVoltage;
    private double loopEma,cachedVoltage=Double.NaN;
    private String cameraStatus="OFF",changeNote="";
    private ShotLog log;
    private List<VisionSource.Observation> pendingCamera=Collections.emptyList();
    private double loopPeak;

    @Override public void init(){
        telemetry=org.firstinspires.ftc.teamcode.biobuzz.PanelsTelemetryBridge.withPanels(telemetry);
        Scheduler.reset();
        if(BULK_CACHING==BulkCaching.AUTO)for(LynxModule hub:hardwareMap.getAll(LynxModule.class))hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Follower follower=Constants.create(hardwareMap);
        Pose saved=PoseStorage.take();poseConfirmed=saved!=null||START_VERIFIED;
        follower.setPose(saved!=null?saved:new Pose(START.x,START.y,START.z));
        drive=new PedroDrive(follower,Constants.foresightConfig);
        // Build the launcher now so a wiring/config error is visible in INIT, never a crash at START.
        if(!AIM_ONLY)buildLauncher();
        telemetry.addLine("INIT: D-pad left=RED, right=BLUE. Check Panels match settings before START.");
    }
    private void buildLauncher(){
        try{launcher=new LauncherController(hardwareMap);launcherError=null;}
        catch(RuntimeException e){launcher=null;launcherError=e.getMessage();}
    }
    @Override public void init_loop(){
        if(gamepad1.dpad_left)ALLIANCE=Alliance.RED;
        if(gamepad1.dpad_right)ALLIANCE=Alliance.BLUE;
        telemetry.addData("alliance",ALLIANCE);telemetry.addData("aim only",AIM_ONLY);
        telemetry.addData("heading / camera",HEADING_CONTROLLER+" / "+CAMERA);
        telemetry.addData("default shot / fire / SOTM",DEFAULT_SHOT_MODE+" / "+DEFAULT_FIRE_MODE+" / "+DEFAULT_SOTM_ENABLED);
        telemetry.addData("starting cell / ball",START_CELL+" / "+DEFAULT_BALL);
        telemetry.addData("valid aim/launcher/vision",aimValid()+" / "+launcherValid()+" / "+visionValid());
        telemetry.addData("pose confirmed",poseConfirmed);
        if(!AIM_ONLY)telemetry.addData("launcher",launcherError==null?(launcher==null?"not built":"ok"):"ERROR: "+launcherError);
        if(!AIM_ONLY&&Calibration.get(DEFAULT_BALL,DEFAULT_SHOT_MODE)==null)telemetry.addLine("WARNING: no calibration profile for default ball/mode");
        if(HOOD_FIXED_HARDWARE&&DEFAULT_SHOT_MODE!=Calibration.Mode.VELOCITY_ONLY)telemetry.addLine("NOTE: fixed hood; START will use VELOCITY_ONLY");
        telemetry.update();
    }
    @Override public void start(){
        latchMatch();aimOnly=AIM_ONLY;volley=Math.max(1,Math.min(8,VOLLEY_SIZE));
        mode=requestedMode=DEFAULT_SHOT_MODE==null||HOOD_FIXED_HARDWARE?Calibration.Mode.VELOCITY_ONLY:DEFAULT_SHOT_MODE; // fixed hood: only VELOCITY_ONLY is meaningful
        fire=requestedFire=DEFAULT_FIRE_MODE==null?FireMode.PRECISION:DEFAULT_FIRE_MODE;
        sotm=requestedSotm=DEFAULT_SOTM_ENABLED;ball=requestedBall=DEFAULT_BALL==null?Calibration.Ball.POLLEN:DEFAULT_BALL;tracker=new HiveTargetTracker();
        if(!aimOnly){
            if(launcher==null)buildLauncher(); // AIM_ONLY changed after INIT, or config fixed in Panels; still never crashes
            profile=Calibration.get(ball,mode);
        }else if(launcher!=null){launcher.stop();launcher=null;}
        try{
            if(CAMERA==Camera.WEBCAM)camera=new WebcamHiveVision(hardwareMap);
            else if(CAMERA==Camera.LIMELIGHT)camera=new LimelightHiveVision(hardwareMap.get(Limelight3A.class,LIMELIGHT));
            if(camera!=null){camera.start();cameraStatus="configured, disabled";}
        }catch(RuntimeException e){cameraStatus="camera failed: "+e.getMessage();closeCamera();}
        if(LOG_SHOTS)try{log=new ShotLog(hardwareMap.appContext.getFilesDir());}catch(Exception e){telemetry.addData("log unavailable",e.getMessage());}
        // Prime one pose sample; thereafter manual() precedes exactly one update() per loop.
        drive.update();sampledAt=System.nanoTime();raw=drive.state();history.add(sampledAt,raw);
    }
    private void closeCamera(){
        pendingCamera=Collections.emptyList();
        if(tracker!=null)tracker.setEnabled(false);
        if(camera!=null){try{camera.close();}catch(RuntimeException ignored){}camera=null;}
    }
    @Override public void loop(){
        long now=System.nanoTime();
        double loopMs=lastLoop==0?0:(now-lastLoop)*1e-6;lastLoop=now;loopPeak=Math.max(loopPeak,loopMs);
        if(loopMs>0)loopEma=loopEma==0?loopMs:loopEma+.1*(loopMs-loopEma);
        boolean motionOk=motionValid();
        ShotSolver.State state=motionOk?motion.update(raw,sampledAt):raw;
        if(motionOk&&sotm&&state.finite())state=RobotMotion.predict(state,Math.min(MAX_POSE_AGE_S,Math.max(0,(now-sampledAt)*1e-9)));
        if(!motionOk)motion.reset();
        if(gamepad1.y&&!py){tracker.manualToggle();pipeline.invalidate();}
        if(gamepad1.right_stick_button&&!prs)tracker.confirmManual();
        if(gamepad1.left_bumper&&!plb&&camera!=null){tracker.setEnabled(!tracker.enabled());pendingCamera=Collections.emptyList();cameraStatus=tracker.enabled()?"ON":"OFF";}
        if(camera!=null&&tracker.enabled()){
            try{
                // A frame captured after the last pose sample is deferred until history catches up.
                if(!pendingCamera.isEmpty()){tracker.ingest(pendingCamera,history,now);pendingCamera=Collections.emptyList();}
                List<VisionSource.Observation> observations=camera.poll();
                long newest=0;for(VisionSource.Observation o:observations)newest=Math.max(newest,o.captureNs);
                if(newest>sampledAt)pendingCamera=observations;else tracker.ingest(observations,history,now);
            }catch(RuntimeException e){cameraStatus="poll failed: "+e.getMessage();closeCamera();}
        }
        if(gamepad1.dpad_up&&!pu)requestedMode=Calibration.Mode.BOTH;
        if(gamepad1.dpad_down&&!pd)requestedMode=Calibration.Mode.VELOCITY_ONLY;
        if(gamepad1.dpad_left&&!pleft)requestedMode=Calibration.Mode.HOOD_ONLY;
        if(gamepad1.dpad_right&&!pright)requestedSotm=!requestedSotm;
        if(gamepad1.b&&!pb)requestedBall=requestedBall==Calibration.Ball.POLLEN?Calibration.Ball.NECTAR:Calibration.Ball.POLLEN;
        if(gamepad1.right_bumper&&!prb)requestedFire=requestedFire==FireMode.PRECISION?FireMode.RAPID:FireMode.PRECISION;
        // Queued changes apply only between pulses with RT released. A change to a missing profile is refused.
        if((launcher==null||!launcher.feeding())&&gamepad1.right_trigger<=.5)applyQueuedChanges(now);
        if(gamepad1.x&&!px){
            // Each command clears only its own state, so an overridden command's end() cannot disarm its replacement.
            final Command[] self=new Command[1];
            self[0]=Command.build().setStart(()->active=true).setExecute(()->{}).setDone(()->false).setEnd(c->{if(shooting==self[0])active=false;}).requiring(drive);
            shooting=self[0];shooting.schedule();
        }
        if(!gamepad1.x&&px&&shooting!=null){shooting.cancel();active=false;pipeline.invalidate();} // launcher disarms itself on next update
        Scheduler.execute();
        boolean override=Math.abs(gamepad1.right_stick_x)>MANUAL_OVERRIDE||!driveValid();
        boolean armed=active&&gamepad1.x;
        boolean changePending=mode!=requestedMode||ball!=requestedBall||sotm!=requestedSotm||fire!=requestedFire;
        // Pause the outward grid while feeding or in a latched volley: setpoints are frozen then, and it keeps pulse timing tight.
        boolean searchAllowed=launcher==null||(!launcher.feeding()&&!launcher.volleyLatched());
        ShotPipeline.Result r=pipeline.update(state,raw,sampledAt,now,armed,override,tracker,profile,ball,sotm,aimOnly,poseConfirmed,changePending,searchAllowed);
        drive.manual(-gamepad1.left_stick_y,gamepad1.left_stick_x,gamepad1.right_stick_x,r.heading());
        // Preset fallback (odometry-free, driver-aimed): hold A without X. Disabled when PRESET_RPM=0.
        boolean preset=!armed&&gamepad1.a&&PRESET_RPM>0&&!aimOnly;
        int previousPulses=launcher==null?0:launcher.completedPulses();
        boolean wasFeeding=launcher!=null&&launcher.feeding();
        if(launcher!=null){
            if(VOLTAGE_COMP_F)launcher.setBatteryVoltage(voltage(now));
            launcher.setLoopPeriod(loopEma*1e-3);
            FeedProfile feedProfile=FeedProfile.of(ball,fire);
            boolean request=gamepad1.right_trigger>.5&&!(armed&&override);
            if(preset)launcher.update(LauncherController.setpoint(PRESET_RPM,HOOD_FIXED_HARDWARE?FIXED_HOOD_DEG:PRESET_HOOD_DEG),true,!changePending,request,now,volley,feedProfile);
            else launcher.update(r.shot,r.allowSpin,r.feedReady,request,now,volley,feedProfile);
        }
        if(log!=null&&launcher!=null){
            boolean completed=launcher.completedPulses()>previousPulses;
            if(completed)log.record("pulse_complete",now,raw,r.shot,launcher,tracker,cachedVoltage);
            else if(wasFeeding&&!launcher.feeding())log.record("pulse_abort",now,raw,r.shot,launcher,tracker,cachedVoltage);
            if(launcher.feeding()&&(!wasFeeding||completed))log.record("pulse_start",now,raw,r.shot,launcher,tracker,cachedVoltage);
        }
        // Commands use the previous end-of-loop sample. Record its actual acquisition time,
        // never relabel it as a new pose. Exactly one follower update applies this loop's drive command.
        drive.update();sampledAt=System.nanoTime();raw=drive.state();history.add(sampledAt,raw);
        px=gamepad1.x;py=gamepad1.y;plb=gamepad1.left_bumper;prb=gamepad1.right_bumper;pu=gamepad1.dpad_up;pd=gamepad1.dpad_down;
        pleft=gamepad1.dpad_left;pright=gamepad1.dpad_right;pb=gamepad1.b;prs=gamepad1.right_stick_button;
        if(TELEMETRY_HZ<=0||now-lastTelemetry>=1e9/TELEMETRY_HZ){lastTelemetry=now;telemetry(r,preset,loopMs,now);}
    }
    private void applyQueuedChanges(long now){
        if(mode==requestedMode&&ball==requestedBall&&sotm==requestedSotm&&fire==requestedFire)return;
        Calibration next=aimOnly?null:Calibration.get(requestedBall,requestedMode);
        boolean hoodModeOnFixed=HOOD_FIXED_HARDWARE&&requestedMode!=mode&&requestedMode!=Calibration.Mode.VELOCITY_ONLY;
        if((!aimOnly&&next==null&&(requestedBall!=ball||requestedMode!=mode))||hoodModeOnFixed){
            changeNote=hoodModeOnFixed?"fixed hood: only VELOCITY_ONLY; change refused":"no "+requestedBall+"/"+requestedMode+" profile; change refused";
            requestedBall=ball;requestedMode=mode;
            if(sotm==requestedSotm&&fire==requestedFire)return;
        }else changeNote="";
        boolean profileChange=requestedBall!=ball||requestedMode!=mode;
        mode=requestedMode;ball=requestedBall;sotm=requestedSotm;fire=requestedFire;
        if(profileChange&&!aimOnly)profile=next;
        if(launcher!=null)launcher.resetReadiness(now); // keeps the wheel spinning
        pipeline.invalidate();
    }
    private void telemetry(ShotPipeline.Result r,boolean preset,double loopMs,long now){
        telemetry.addData("pose x/y/h","%.1f %.1f %.1f",raw.p.x,raw.p.y,Math.toDegrees(raw.h));
        telemetry.addData("pose / field verified",poseConfirmed+" / "+FIELD_VERIFIED);
        telemetry.addData("alliance / cell",alliance()+" / "+tracker.sign());telemetry.addData("cell confirmed",tracker.confirmed(now));
        telemetry.addData("target",r.nominalFallback?"odometry (vision shot infeasible)":tracker.status);telemetry.addData("vision",cameraStatus);
        telemetry.addData("filter accepted/rejected","%d/%d",tracker.filter.accepted,tracker.filter.rejected);
        if(camera instanceof LimelightHiveVision)telemetry.addData("LL tag F/L/U",((LimelightHiveVision)camera).diagnostics);
        telemetry.addData("mode / ball / fire / SOTM",mode+" / "+ball+" / "+fire+" / "+sotm);
        if(!changeNote.isEmpty())telemetry.addData("change",changeNote);
        if(r.shot!=null){telemetry.addData("distance / TOF / lead","%.2f / %.3f / %.2f",r.shot.distance,r.shot.tof,r.shot.lead);telemetry.addData("heading / predicted error deg","%.1f / %.1f",Math.toDegrees(r.shot.heading),Math.toDegrees(r.shot.error));telemetry.addData("solution",r.shot.reason+(r.shot.truncated?" (budget)":""));}
        telemetry.addData("shot gate",preset?"PRESET (driver-aimed, no cell check)":r.gate);telemetry.addData("heading controller",headingController());
        if(launcher!=null){
            telemetry.addData("RPM target/actual","%.0f / %.0f",launcher.targetRpm(),launcher.lastMeasuredRpm());telemetry.addData("hood target",launcher.targetHood());
            telemetry.addData("launcher",launcher.status());telemetry.addData("pulses",launcher.completedPulses()+" / "+volley);
            telemetry.addData("on / off / volley s","%.3f / %.3f / %.3f",launcher.lastOnS(),launcher.lastOffS(),launcher.lastVolleyS());
            telemetry.addData("spin-up s / dip rpm / recovery s","%.2f / %.0f / %.3f",launcher.spinUpS(),launcher.lastDipRpm(),launcher.lastRecoveryS());
            telemetry.addData("READY TO FEED",(preset||r.feedReady)&&launcher.ready()&&FEEDER_VERIFIED);
        }else if(!aimOnly)telemetry.addData("launcher","UNAVAILABLE: "+(launcherError==null?"not built":launcherError));
        telemetry.addData("valid aim/launcher/vision",r.aimSettingsOk+" / "+launcherValid()+" / "+visionValid());
        telemetry.addData("loop / avg / peak / solve ms","%.1f / %.1f / %.1f / %.2f",loopMs,loopEma,loopPeak,r.solveMs);
        if(outward())telemetry.addData("grid pass ms (wall)",r.searchPassMs);
        telemetry.addData("battery V",voltage(now));telemetry.update();
    }
    /** Hardware voltage read at most 5 Hz. */
    private double voltage(long now){
        if(now-lastVoltage<200_000_000L&&Double.isFinite(cachedVoltage))return cachedVoltage;
        lastVoltage=now;double v=Double.POSITIVE_INFINITY;
        for(VoltageSensor sensor:hardwareMap.voltageSensor){double x=sensor.getVoltage();if(x>0)v=Math.min(v,x);}
        return cachedVoltage=Double.isFinite(v)?v:Double.NaN;
    }
    @Override public void stop(){
        try{if(shooting!=null)shooting.cancel();Scheduler.reset();}
        finally{try{if(launcher!=null)launcher.stop();}finally{try{if(drive!=null)drive.stop();}finally{closeCamera();if(log!=null)log.close();}}}
    }
}
