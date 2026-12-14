package org.firstinspires.ftc.teamcode.aimv3;

import java.io.*;
import java.util.Locale;

/**
 * Optional event-only CSV in app files; not a physical ball sensor. Flush only at stop.
 */
public final class ShotLog implements AutoCloseable {
    private final PrintWriter out;

    public ShotLog(File dir) throws IOException {
        out = new PrintWriter(new BufferedWriter(new FileWriter(new File(dir, "biobuzz-shots-" + System.currentTimeMillis() + ".csv"))));
        out.println("event,monotonic_ns,x,y,heading,vx,vy,omega,target_heading,distance,tof,rpm_set,rpm_measured,hood,cell,vision_fresh,voltage,pulse_index,on_s,off_s,volley_s,dip_rpm,recovery_s");
    }

    public void record(String event, long nowNs, ShotSolver.State state, ShotSolver.Solution shot, LauncherController launcher, HiveTargetTracker tracker, double voltage) {
        out.printf(Locale.US, "%s,%d,%.4f,%.4f,%.6f,%.4f,%.4f,%.6f,%.6f,%.4f,%.5f,%.2f,%.2f,%.3f,%d,%b,%.3f,%d,%.4f,%.4f,%.4f,%.1f,%.4f%n", event, nowNs, state.p.x, state.p.y, state.h, state.v.x, state.v.y, state.omega, shot == null ? Double.NaN : shot.heading, shot == null ? Double.NaN : shot.distance, shot == null ? Double.NaN : shot.tof, launcher.targetRpm(), launcher.lastMeasuredRpm(), launcher.targetHood(), tracker.sign(), tracker.visionFresh(nowNs), voltage,
                launcher.completedPulses(), launcher.lastOnS(), launcher.lastOffS(), launcher.lastVolleyS(), launcher.lastDipRpm(), launcher.lastRecoveryS());
    }

    public void close() {
        out.close();
    }
}
