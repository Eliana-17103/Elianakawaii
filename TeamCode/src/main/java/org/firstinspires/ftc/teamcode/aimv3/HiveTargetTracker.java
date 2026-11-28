package org.firstinspires.ftc.teamcode.aimv3;
import java.util.List;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
/** State machine: two consistent fresh frames confirm an up cell; contrary/ambiguous frames inhibit firing.
 * Vision never alters odometry. After loss, driver can explicitly confirm the nominal cell using Y.
 */
public final class HiveTargetTracker {
    public final TargetKalman filter=new TargetKalman();
    private final boolean cameraVerified;
    public HiveTargetTracker(){this(CAMERA_VERIFIED);}
    HiveTargetTracker(boolean cameraVerified){this.cameraVerified=cameraVerified;}
    private int sign=HiveGeometry.startingSign(),pending=0,count=0;private long lastGood=0,lastFrame=0;
    private boolean enabled,confirmed,transition;
    private Vec pendingPoint;
    public String status="manual cell unconfirmed";
    public void setEnabled(boolean b){enabled=b;filter.reset();pending=count=0;lastGood=lastFrame=0;transition=false;confirmed=false;status=b?"waiting for vision":"manual cell unconfirmed";}
    public boolean enabled(){return enabled;}
    public void manualToggle(){sign=-sign;confirmManual();}
    public void confirmManual(){filter.reset();pending=count=0;lastGood=0;transition=false;confirmed=true;status="manual cell confirmed";}
    public int sign(){return sign;}
    public boolean confirmed(long now){return confirmed&&!transition&&(!enabled||lastGood==0||now-lastGood<=VISION_HOLD*1e9);}
    public void ingest(List<VisionSource.Observation> list,PoseHistory history,long now){
        if(!enabled||!cameraVerified||list==null||list.isEmpty())return;
        long newest=0;for(VisionSource.Observation o:list)if(o.captureNs<=now)newest=Math.max(newest,o.captureNs);
        if(newest<=lastFrame||now-newest>MAX_VISION_AGE*1e9)return;lastFrame=newest;
        int seen=0; boolean ambiguous=false, currentDown=false;Vec sum=new Vec(0,0,0);double weights=0,bestSigma=Double.POSITIVE_INFINITY;
        for(VisionSource.Observation o:list){
            if(o.captureNs!=newest||!o.robotPoint.finite()||!o.worldOffset.finite()||!Double.isFinite(o.sigma)||o.sigma<=0||o.sigma>30)continue;
            if(!o.up){if(o.sign==sign)currentDown=true;continue;}
            ShotSolver.State at=history.at(o.captureNs);if(at==null||Math.abs(at.omega)>3)continue;
            Vec world=at.p.add(o.robotPoint.yaw(at.h)).add(o.worldOffset);
            if(!world.finite()||world.z<45||world.z>75)continue;
            if(seen!=0&&seen!=o.sign){ambiguous=true;continue;}seen=o.sign;
            double w=1/(o.sigma*o.sigma);sum=sum.add(world.mul(w));weights+=w;bestSigma=Math.min(bestSigma,o.sigma);
        }
        if(ambiguous||(seen==0&&currentDown)||(seen==sign&&currentDown)){transition=true;confirmed=false;pending=count=0;status="transition/ambiguous";return;}
        if(seen==0||weights==0)return;
        if(!confirmed||transition||seen!=sign||lastGood==0||now-lastGood>VISION_HOLD*1e9){
            Vec observed=sum.mul(1/weights);
            if(pending==seen&&pendingPoint!=null&&pendingPoint.sub(observed).norm()<8)count++;else{pending=seen;count=1;}
            pendingPoint=observed;
            transition=true;confirmed=false;status="confirming cell";
            if(count<2)return;
            sign=seen;filter.reset();transition=false;confirmed=true;pending=count=0;
        }
        // Same-frame tags are correlated: do not artificially reduce covariance by tag count.
        if(filter.update(sum.mul(1/weights),bestSigma,newest)){lastGood=newest;status="vision locked";}
        else {transition=true;confirmed=false;status="vision outlier";}
    }
    public HiveGeometry.Cell target(long now){
        if(enabled&&lastGood!=0&&now-lastGood<=VISION_HOLD*1e9&&!transition&&filter.estimate()!=null)return new HiveGeometry.Cell(sign,filter.estimate());
        if(enabled&&lastGood!=0&&now-lastGood>VISION_HOLD*1e9)status="vision stale; confirm Y/RS";
        return HiveGeometry.nominal(sign);
    }
}
