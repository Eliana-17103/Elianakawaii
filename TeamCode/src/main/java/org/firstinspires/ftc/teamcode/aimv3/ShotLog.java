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

    public void record(String event, long now, ShotSolver.State s, ShotSolver.Solution shot, LauncherController l, HiveTargetTracker tracker, double voltage) {
        out.printf(Locale.US, "%s,%d,%.4f,%.4f,%.6f,%.4f,%.4f,%.6f,%.6f,%.4f,%.5f,%.2f,%.2f,%.3f,%d,%b,%.3f,%d,%.4f,%.4f,%.4f,%.1f,%.4f%n", event, now, s.p.x, s.p.y, s.h, s.v.x, s.v.y, s.omega, shot == null ? Double.NaN : shot.heading, shot == null ? Double.NaN : shot.distance, shot == null ? Double.NaN : shot.tof, l.targetRpm(), l.lastMeasuredRpm(), l.targetHood(), tracker.sign(), tracker.visionFresh(now), voltage,
                l.completedPulses(), l.lastOnS(), l.lastOffS(), l.lastVolleyS(), l.lastDipRpm(), l.lastRecoveryS());
    }

    public void close() {
        out.close();
    }
}
