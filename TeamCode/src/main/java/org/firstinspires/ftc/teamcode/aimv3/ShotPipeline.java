package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/** OpMode-independent aim/solve/gate step. TeleOp and Autonomous call update() once per loop and pass
 * the Result to LauncherController.update(...) and the drive's heading target. No hardware access. */
public final class ShotPipeline {
    public static final class Result {
        public ShotSolver.Solution shot; public HiveGeometry.Cell target;
        public boolean aim, allowSpin, feedReady, poseFresh, motionReady, cellReady, nominalFallback, aimSettingsOk;
        public double solveMs, searchPassMs=Double.NaN; public String gate="idle";
        /** Heading for the drive, or null when not aiming. */
        public Double heading(){return aim&&shot!=null&&Double.isFinite(shot.heading)?shot.heading:null;}
    }
    private Vec cachedUV; private long lastSearch; private int cachedSign;
    private ShotSolver.Search pass; private double lastPassMs=Double.NaN;
    public void invalidate(){cachedUV=null;lastSearch=0;pass=null;}

    /**
     * @param state         filtered (and, with SOTM, extrapolated) state used for solving
     * @param raw           last raw Pedro sample; sampledAt its acquisition time
     * @param armed         driver/auto wants to shoot (TeleOp: X held and command active)
     * @param override      manual turn override cancels aiming (spin intent unaffected)
     * @param changePending a queued ball/mode/fire-mode change blocks new feeding
     * @param searchAllowed  false pauses the outward grid (e.g. while feeding or during a latched volley)
     */
    public Result update(ShotSolver.State state,ShotSolver.State raw,long sampledAt,long now,boolean armed,boolean override,
                         HiveTargetTracker tracker,Calibration profile,Calibration.Ball ball,boolean sotm,boolean aimOnly,
                         boolean poseConfirmed,boolean changePending,boolean searchAllowed){
        Result r=new Result();
        r.aimSettingsOk=aimValid();
        r.aim=armed&&state.finite()&&r.aimSettingsOk&&!override;
        r.target=r.aimSettingsOk?tracker.target(now):HiveGeometry.nominal(tracker.sign());
        double radius=ball==Calibration.Ball.NECTAR?NECTAR_RADIUS:POLLEN_RADIUS;
        long before=System.nanoTime();
        if(r.aim){
            if(cachedSign!=r.target.sign){invalidate();cachedSign=r.target.sign;}
            Calibration use=aimOnly?null:profile;
            if(use!=null&&outward()&&INCREMENTAL_SEARCH){
                // Bounded per-loop cost: one slice of the grid pass, then aim with the cached (or center) point.
                if(pass==null&&searchAllowed&&(lastSearch==0||now-lastSearch>=1e9/OPTIMIZER_HZ)){pass=new ShotSolver.Search();pass.started=now;lastSearch=now;}
                if(pass!=null&&searchAllowed&&ShotSolver.searchSlice(pass,state,r.target,use,radius,sotm,(long)(SOLVER_BUDGET_MS*1e6))){
                    cachedUV=pass.bestUV();lastPassMs=(now-pass.started)*1e-6;pass=null;
                }
                r.shot=ShotSolver.solve(state,r.target,use,radius,sotm,false,cachedUV);
            }else{
                boolean search=use!=null&&outward()&&searchAllowed&&(lastSearch==0||now-lastSearch>=1e9/OPTIMIZER_HZ);
                r.shot=ShotSolver.solve(state,r.target,use,radius,sotm,search,outward()?cachedUV:null);
                if(search){lastSearch=now;if(r.shot.valid){Vec d=r.shot.entry.sub(r.target.center);cachedUV=new Vec(d.dot(r.target.axis),d.dot(r.target.tangent),0);}else cachedUV=null;}
            }
            // A vision-corrected geometry can be temporarily infeasible even when odometry is valid.
            HiveGeometry.Cell nominal=HiveGeometry.nominal(r.target.sign);
            if(use!=null&&!r.shot.valid&&r.target.center.sub(nominal.center).norm()>.01){
                ShotSolver.Solution fallback=ShotSolver.solve(state,nominal,use,radius,sotm,false,null);
                if(fallback.valid){r.shot=fallback;r.nominalFallback=true;cachedUV=null;}
            }
        }
        r.solveMs=(System.nanoTime()-before)*1e-6;r.searchPassMs=lastPassMs;
        // Spin authorization depends on odometry/field only, never on aim, vision or heading settings.
        r.allowSpin=armed&&raw.finite()&&poseConfirmed&&FIELD_VERIFIED&&!aimOnly;
        boolean trajectory=r.shot!=null&&r.shot.valid;
        r.poseFresh=(System.nanoTime()-sampledAt)*1e-9<=MAX_POSE_AGE_S;
        r.motionReady=r.poseFresh&&trajectory&&ShotSolver.ready(state,r.shot,sotm)&&Math.abs(raw.omega)<=MAX_OMEGA&&raw.v.xy()<=(sotm?MAX_SPEED:MAX_STATIC_SPEED);
        r.cellReady=tracker.confirmed(now)&&(r.nominalFallback||!tracker.settling(now));
        r.feedReady=r.allowSpin&&r.aim&&r.cellReady&&r.motionReady&&!changePending;
        r.gate=!r.aimSettingsOk?"invalid aim settings":!armed?"hold X":override?"manual turn override":!raw.finite()?"invalid odometry"
            :!r.poseFresh?"stale odometry sample":aimOnly?"aim only":!poseConfirmed||!FIELD_VERIFIED?"unverified pose/field"
            :!r.cellReady?"confirm cell / target settling":!trajectory?(r.shot==null?"no shot":r.shot.reason)
            :!r.motionReady?"heading / motion error":changePending?"release RT to apply queued change":"aim ready";
        return r;
    }
}
