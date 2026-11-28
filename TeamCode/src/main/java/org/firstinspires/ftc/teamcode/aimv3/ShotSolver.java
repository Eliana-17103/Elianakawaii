package org.firstinspires.ftc.teamcode.aimv3;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
public final class ShotSolver {
    public static final double G=386.09;
    public static final class State {
        public final Vec p,v; public final double h,omega;
        public State(Vec p,double h,Vec v,double omega){this.p=p;this.h=h;this.v=v;this.omega=omega;}
        public boolean finite(){return p.finite()&&v.finite()&&Double.isFinite(h)&&Double.isFinite(omega);}
    }
    public static final class Solution {
        public double heading,distance,rpm,hood,tof,descent,lead,error,arm,impactProxy;
        public boolean valid; public String reason="not solved"; public Vec entry;
    }
    /** Use measured stationary range/time to infer horizontal and vertical release speed. Ideal gravity only. */
    private static double[] flight(Calibration c,double d,double targetZ){
        double t=c.tof.get(d), vh=d/t, vz=(c.referenceZ-c.releaseZ)/t+.5*G*t;
        double disc=vz*vz-2*G*(targetZ-c.releaseZ);
        if(disc<=0||vz-G*t>=0)return null; // calibration itself must be on falling branch
        double actual=(vz+Math.sqrt(disc))/G;
        return new double[]{actual,vh,vz};
    }
    private static final class Eval {
        double residual,heading,t,vh,vz,lead; Vec exit,velocity;
    }
    private static Eval evaluate(State s,Vec target,Calibration c,double d,boolean sotm){
        double[] f=flight(c,d,target.z); if(f==null)return null;
        double t=f[0],h=Math.atan2(target.y-s.p.y,target.x-s.p.x)-SHOOTER_YAW;
        Vec origin=s.p.add(sotm?s.v.mul(RELEASE_DELAY):new Vec(0,0,0));
        Vec exit=null,inherit=null,delta=null;
        boolean done=false;
        // Jointly solve the rotated shooter offset, shooter velocity at release, and target bearing.
        for(int i=0;i<30;i++){
            Vec r=new Vec(SHOOTER.x,SHOOTER.y,0).yaw(h);
            exit=origin.add(r).add(new Vec(0,0,c.releaseZ));
            inherit=sotm?s.v.add(new Vec(-s.omega*r.y,s.omega*r.x,0)):new Vec(0,0,0);
            delta=target.sub(exit).sub(inherit.mul(t));
            if(delta.xy()<1e-6)return null;
            double next=Vec.wrap(Math.atan2(delta.y,delta.x)-SHOOTER_YAW);
            if(Math.abs(Vec.wrap(next-h))<1e-7){done=true;break;}
            h=next;
        }
        if(!done)return null;
        Eval e=new Eval();e.heading=h;e.t=t;e.vh=f[1];e.vz=f[2];e.exit=exit;
        e.residual=delta.xy()-f[1]*t;e.lead=inherit.xy()*t;
        e.velocity=new Vec(f[1]*Math.cos(h+SHOOTER_YAW),f[1]*Math.sin(h+SHOOTER_YAW),f[2]-G*t).add(inherit);
        return e;
    }
    public static Solution solve(State s,HiveGeometry.Cell cell,Calibration c,double radius,boolean sotm){
        Solution preview=new Solution();preview.entry=cell.center;
        preview.heading=Vec.wrap(Math.atan2(cell.center.y-s.p.y,cell.center.x-s.p.x)-SHOOTER_YAW);
        preview.distance=cell.center.sub(s.p.add(new Vec(SHOOTER.x,SHOOTER.y,0).yaw(s.h))).xy();
        if(!s.finite()){preview.reason="invalid odometry";return preview;}
        if(c==null){preview.reason="no calibration profile";return preview;}
        if(Math.abs(c.releaseZ-SHOOTER.z)>.5){preview.reason="calibration exit height mismatch";return preview;}
        double best=-Double.MAX_VALUE;
        Solution answer=preview;
        int n=ENABLE_OUTWARD_OPTIMIZATION?4:0;
        for(int a=-n;a<=n;a++)for(int b=-n;b<=n;b++){
            double u=a*1.5,v=b*1.5;
            if(HiveGeometry.clearance(u,v)<radius+MARGIN)continue;
            Vec p=cell.point(u,v);
            Solution candidate=solvePoint(s,cell,p,c,radius,sotm);
            if(!candidate.valid){if(answer==preview)preview.reason=candidate.reason;continue;}
            // Prefer outward entry while penalizing lateral displacement; this is a heuristic, not impact torque simulation.
            double score=candidate.impactProxy-100*Math.abs(a)-80*Math.abs(b);
            if(score>best){best=score;answer=candidate;}
        }
        return answer;
    }
    private static Solution solvePoint(State s,HiveGeometry.Cell cell,Vec p,Calibration c,double radius,boolean sotm){
        Solution out=new Solution();out.entry=p;out.reason="no calibrated root";
        double lo=c.tof.minDistance(),hi=c.tof.maxDistance(),prevD=lo; Eval prev=null, root=null;double d=lo;
        // Scan for a bracket, then bisect. Never extrapolate or silently clamp lead.
        for(int i=0;i<=48;i++){
            double x=lo+(hi-lo)*i/48;Eval e=evaluate(s,p,c,x,sotm);
            if(e==null){prev=null;continue;}
            if(Math.abs(e.residual)<.02){root=e;d=x;break;}
            if(prev!=null&&Math.signum(prev.residual)!=Math.signum(e.residual)){
                double a=prevD,b=x;Eval ea=prev;
                for(int k=0;k<35;k++){
                    d=(a+b)/2;root=evaluate(s,p,c,d,sotm);if(root==null)break;
                    if(Math.abs(root.residual)<.02)break;
                    if(Math.signum(root.residual)==Math.signum(ea.residual)){a=d;ea=root;}else b=d;
                }
                if(root!=null&&Math.abs(root.residual)<.03)break;root=null;
            }
            prev=e;prevD=x;
        }
        if(root==null)return out;
        out.heading=root.heading;out.distance=d;out.tof=root.t;out.lead=root.lead;
        out.rpm=c.rpm.get(d);out.hood=c.hood.get(d);
        out.descent=Math.atan2(-root.velocity.z,root.velocity.xy());
        out.error=Vec.wrap(out.heading-(s.h+s.omega*RELEASE_DELAY));
        out.arm=p.sub(cell.center).dot(cell.outward)+OPENING_OUTWARD;
        if(!Double.isFinite(out.rpm)||!Double.isFinite(out.hood)||out.rpm<MIN_RPM||out.rpm>MAX_RPM||out.hood<HOOD_MIN||out.hood>HOOD_MAX){out.reason="actuator limit";return out;}
        if(root.lead>MAX_LEAD){out.reason="lead limit";return out;}
        if(!HiveGeometry.passage(cell,p,root.velocity,radius)){out.reason="entry clearance/direction";return out;}
        out.impactProxy=HiveGeometry.impactProxy(cell,p,root.velocity,radius);
        out.valid=true;out.reason="ok";return out;
    }
    public static boolean ready(State state,Solution s,boolean sotm){
        return s.valid&&Math.abs(s.error)<=Math.atan2(LATERAL_TOL,Math.max(1,s.distance))
            &&Math.abs(state.omega)<=MAX_OMEGA&&state.v.xy()<=(sotm?MAX_SPEED:MAX_STATIC_SPEED);
    }
}
