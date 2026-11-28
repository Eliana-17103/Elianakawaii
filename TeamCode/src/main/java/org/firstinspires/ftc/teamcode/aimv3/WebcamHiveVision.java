package org.firstinspires.ftc.teamcode.aimv3;
import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.*;
import java.util.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
/** SDK 12 cluster pose is already at the cell opening. Camera must face forward, zero roll. */
public final class WebcamHiveVision implements VisionSource {
    private final VisionPortal portal;private final AprilTagProcessor processor;
    public WebcamHiveVision(HardwareMap hw){
        processor=new AprilTagProcessor.Builder().setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
            .setOutputUnits(DistanceUnit.INCH,AngleUnit.DEGREES).build();
        portal=new VisionPortal.Builder().setCamera(hw.get(WebcamName.class,WEBCAM))
            .setCameraResolution(new Size(640,480)).addProcessor(processor).build();
    }
    public void start(){} // portal starts streaming when created; close once at OpMode stop
    public void close(){portal.close();}
    public List<Observation> poll(){
        List<Observation> out=new ArrayList<>();List<AprilTagDetection> ds=processor.getFreshDetections();if(ds==null)return out;
        for(AprilTagDetection d:ds){
            if(!(d instanceof AprilTagClusterDetection)||d.ftcPose==null)continue;
            AprilTagClusterDetection c=(AprilTagClusterDetection)d;
            String name=c.metadata.name.toUpperCase(Locale.ROOT);
            if(!name.startsWith(ALLIANCE.name()))continue;
            if(!name.contains("AUDIENCE")&&!name.contains("SCORING"))continue;
            double roll=Math.abs(d.ftcPose.roll);
            if(!Double.isFinite(roll)||!Double.isFinite(d.ftcPose.range)||d.ftcPose.range>120)continue;
            // Wider margin than official 90 degree boundary; ambiguous treated as not up.
            boolean up=roll<70;
            Vec point=VisionSource.cameraToRobot(new Vec(d.ftcPose.y,-d.ftcPose.x,d.ftcPose.z));
            // Field inherited in SDK 11; reflection avoids relying on an unverified SDK 12 field declaration.
            // Fail closed, never substitute receipt time if unavailable.
            long capture;try{capture=d.getClass().getField("frameAcquisitionNanoTime").getLong(d);}catch(ReflectiveOperationException e){continue;}
            out.add(new Observation(HiveGeometry.cellSign(name.contains("AUDIENCE")),up,point,new Vec(0,0,0),capture,1+.0005*d.ftcPose.range*d.ftcPose.range));
        }
        return out;
    }
}
