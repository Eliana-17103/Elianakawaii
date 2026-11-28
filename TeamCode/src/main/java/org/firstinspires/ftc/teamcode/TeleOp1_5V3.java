package org.firstinspires.ftc.teamcode;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.*;
import org.firstinspires.ftc.teamcode.aimv3.*;
import org.firstinspires.ftc.teamcode.pedro.procedures.Constants;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import java.util.*;
@TeleOp(name="TeleOp1_5 V3",group="TeleOp")
public final class TeleOp1_5V3 extends OpMode {
    private PedroDrive drive;private LauncherController launcher;private VisionSource camera;
    private final PoseHistory history=new PoseHistory();private final HiveTargetTracker tracker=new HiveTargetTracker();
    private Calibration.Mode mode=Calibration.Mode.VELOCITY_ONLY;private Calibration.Ball ball=Calibration.Ball.POLLEN;
    private Calibration profile;private boolean sotm,active,poseConfirmed;
    private boolean px,py,plb,pu,pd,pleft,pright,pb,prs;
    private Command shooting;
    private ShotSolver.State state;private ShotSolver.Solution shot;private long now;
    private String cameraStatus="OFF";
    @Override public void init(){
        Scheduler.reset();
        // Only project-specific wiring: change the Constants import/factory if your generated file differs.
        Follower f=Constants.create(hardwareMap);
        Pose saved=PoseStorage.take();poseConfirmed=saved!=null||START_VERIFIED;
        f.setPose(saved!=null?saved:new Pose(START.x,START.y,START.z));
        drive=new PedroDrive(f,Constants.foresightConfig);launcher=new LauncherController(hardwareMap);
        profile=Calibration.get(ball,mode);
        try{if(CAMERA==Camera.WEBCAM)camera=new WebcamHiveVision(hardwareMap);
            else if(CAMERA==Camera.LIMELIGHT)camera=new LimelightHiveVision(hardwareMap.get(Limelight3A.class,LIMELIGHT));
            if(camera!=null)cameraStatus="configured, disabled";
        }catch(RuntimeException e){cameraStatus="camera init failed: "+e.getMessage();camera=null;}
    }
    @Override public void start(){if(camera!=null)try{camera.start();}catch(RuntimeException e){cameraStatus="camera start failed";camera.close();camera=null;}}
    @Override public void loop(){
        // Exactly one normal follower update per loop; manual commands take effect on the next update.
        drive.update();now=System.nanoTime();state=drive.state();history.add(now,state);
        if(gamepad1.y&&!py)tracker.manualToggle();
        if(gamepad1.right_stick_button&&!prs)tracker.confirmManual();
        if(gamepad1.left_bumper&&!plb&&camera!=null){tracker.setEnabled(!tracker.enabled());cameraStatus=tracker.enabled()?"ON":"OFF";}
        if(camera!=null){try{List<VisionSource.Observation> obs=camera.poll();tracker.ingest(obs,history,now);
                if(!obs.isEmpty()){VisionSource.Observation o=obs.get(0);telemetry.addData("camera point F/L/U","%.1f %.1f %.1f",o.robotPoint.x,o.robotPoint.y,o.robotPoint.z);telemetry.addData("camera cell up",o.up);}
            }catch(RuntimeException e){tracker.setEnabled(false);cameraStatus="poll failed: "+e.getMessage();try{camera.close();}catch(RuntimeException ignored){}camera=null;}}
        Calibration.Mode oldMode=mode;Calibration.Ball oldBall=ball;
        if(gamepad1.dpad_up&&!pu)mode=Calibration.Mode.BOTH;
        if(gamepad1.dpad_down&&!pd)mode=Calibration.Mode.VELOCITY_ONLY;
        if(gamepad1.dpad_left&&!pleft)mode=Calibration.Mode.HOOD_ONLY;
        if(gamepad1.dpad_right&&!pright)sotm=!sotm;
        if(gamepad1.b&&!pb)ball=ball==Calibration.Ball.POLLEN?Calibration.Ball.NECTAR:Calibration.Ball.POLLEN;
        if(mode!=oldMode||ball!=oldBall){profile=Calibration.get(ball,mode);launcher.stop();}
        // Calculate one immutable-for-this-loop solution before any command reads it.
        HiveGeometry.Cell target=tracker.target(now);
        shot=ShotSolver.solve(state,target,profile,ball==Calibration.Ball.POLLEN?POLLEN_RADIUS:NECTAR_RADIUS,sotm);
        if(gamepad1.x&&!px){shooting=Command.build().setStart(()->active=true).setExecute(()->{})
            .setDone(()->false).setEnd(c->{active=false;launcher.stop();}).requiring(drive,launcher);shooting.schedule();}
        if(!gamepad1.x&&px&&shooting!=null){shooting.cancel();active=false;launcher.stop();}
        Scheduler.execute();
        boolean aim=active&&gamepad1.x&&state.finite();
        boolean authorized=aim&&poseConfirmed&&FIELD_VERIFIED&&tracker.confirmed(now)&&(!tracker.enabled()||CAMERA_VERIFIED);
        boolean ready=authorized&&ShotSolver.ready(state,shot,sotm);
        drive.manual(-gamepad1.left_stick_y,gamepad1.left_stick_x,gamepad1.right_stick_x,aim?shot.heading:null);
        launcher.update(shot,authorized,ready,gamepad1.right_trigger>.5,now);
        px=gamepad1.x;py=gamepad1.y;plb=gamepad1.left_bumper;pu=gamepad1.dpad_up;pd=gamepad1.dpad_down;
        pleft=gamepad1.dpad_left;pright=gamepad1.dpad_right;pb=gamepad1.b;prs=gamepad1.right_stick_button;
        telemetry.addData("pose x/y/h","%.1f %.1f %.1f",state.p.x,state.p.y,Math.toDegrees(state.h));
        telemetry.addData("pose confirmed",poseConfirmed);telemetry.addData("cell",tracker.sign());telemetry.addData("target",tracker.status);
        telemetry.addData("vision",cameraStatus);if(camera instanceof LimelightHiveVision)telemetry.addData("LL tag F/L/U",((LimelightHiveVision)camera).diagnostics);telemetry.addData("target filter accepted/rejected","%d/%d",tracker.filter.accepted,tracker.filter.rejected);
        telemetry.addData("mode / ball",mode+" / "+ball);telemetry.addData("SOTM",sotm);
        telemetry.addData("distance/TOF/lead","%.2f / %.3f / %.2f",shot.distance,shot.tof,shot.lead);
        telemetry.addData("descent / predicted error deg","%.1f / %.1f",Math.toDegrees(shot.descent),Math.toDegrees(shot.error));
        telemetry.addData("RPM target/actual","%.0f / %.0f",launcher.targetRpm(),launcher.measuredRpm());
        telemetry.addData("hood target",launcher.targetHood());telemetry.addData("solution",shot.reason);
        telemetry.addData("authorized",authorized);telemetry.addData("READY TO FEED",ready&&launcher.ready()&&FEEDER_VERIFIED);telemetry.update();
    }
    @Override public void stop(){try{if(shooting!=null)shooting.cancel();Scheduler.reset();}finally{
        try{if(launcher!=null)launcher.stop();}finally{try{if(drive!=null)drive.stop();}finally{if(camera!=null)camera.close();}}}}
}
