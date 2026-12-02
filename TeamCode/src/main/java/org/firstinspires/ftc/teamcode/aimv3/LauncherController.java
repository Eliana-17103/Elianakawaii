package org.firstinspires.ftc.teamcode.aimv3;

import com.qualcomm.robotcore.hardware.*;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Sole launcher hardware owner. OpMode-independent: TeleOp, Autonomous and calibration all call update().
 * Three layers: hard faults (stop now), arming (spin intent), feed authorization (valid shot + aim + readiness).
 * A latched pulse freezes RPM/hood until it ends; RAPID also latches them for the whole volley.
 */
public final class LauncherController {
    private final LaunchTable hoodMap;
    private final DcMotorEx flywheel;
    private final Servo hood;
    private final DcMotor feeder;
    private final FeedSequencer feed = new FeedSequencer();
    private double rpm, hoodDeg = Double.NaN, settleAnchor = Double.NaN, p, i, d, f = Double.NaN;
    private double pulsePower, lastTps = Double.NaN, lastFeed = Double.NaN, voltage = Double.NaN, loopS;
    private long inTol, hoodChanged, spinDownUntil, spinStart, pulseEnd;
    private boolean ready, gainsApplied, coasting, volleyLatched, tracking;
    private double lastMeasured = Double.NaN, spinUpS = Double.NaN, dipRpm = Double.NaN, recoveryS = Double.NaN, dipMin, dipTol = RPM_TOL;
    private String status = "idle";

    public LauncherController(HardwareMap hw) {
        flywheel = hw.get(DcMotorEx.class, FLYWHEEL);
        hood = HOOD_FIXED_HARDWARE ? null : hw.get(Servo.class, HOOD);
        // Feeder may be absent while tuning only the flywheel.
        feeder = FEEDER_VERIFIED ? hw.get(DcMotor.class, FEEDER) : hw.tryGet(DcMotor.class, FEEDER);
        flywheel.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (SHOOTER_VERIFIED && (!Double.isFinite(TICKS_PER_FLYWHEEL_REV) || TICKS_PER_FLYWHEEL_REV <= 0 || !launcherValid() || (KP == 0 && KF == 0)))
            throw new IllegalArgumentException("Set measured encoder ratio and tuned PIDF first");
        if (SHOOTER_VERIFIED && hood != null) {
            for (double x : HOOD_MAP_SERVO)
                if (!Double.isFinite(x) || x < 0 || x > 1)
                    throw new IllegalArgumentException("hood map servo bounds");
            hoodMap = new LaunchTable(HOOD_MAP_DEG, HOOD_MAP_SERVO).useLinear();
            if (!hoodMap.inRange(HOOD_MIN) || !hoodMap.inRange(HOOD_MAX))
                throw new IllegalArgumentException("hood map must cover mechanical range");
        } else hoodMap = null;
        if (SHOOTER_VERIFIED && hood == null && !(FIXED_HOOD_DEG >= HOOD_MIN && FIXED_HOOD_DEG <= HOOD_MAX))
            throw new IllegalArgumentException("FIXED_HOOD_DEG outside HOOD_MIN..HOOD_MAX");
        stop();
    }

    /**
     * A valid setpoint for presets, calibration and Autonomous (no solver involved).
     */
    public static ShotSolver.Solution setpoint(double rpm, double hoodDeg) {
        ShotSolver.Solution s = new ShotSolver.Solution();
        s.rpm = rpm;
        s.hood = hoodDeg;
        s.valid = true;
        s.reason = "setpoint";
        return s;
    }

    /**
     * Optional inputs. Voltage is used only when VOLTAGE_COMP_F; loop period only when FEED_END_EARLY.
     */
    public void setBatteryVoltage(double v) {
        voltage = v;
    }

    public void setLoopPeriod(double s) {
        loopS = Double.isFinite(s) && s > 0 && s < .2 ? s : 0;
    }

    /**
     * Hardware read. Telemetry/logging should use lastMeasuredRpm() to avoid an extra hub transaction.
     */
    public double measuredRpm() {
        return lastMeasured = flywheel.getVelocity() * 60 / TICKS_PER_FLYWHEEL_REV;
    }

    /**
     * Value from this loop's update() read (NaN before the first spinning update).
     */
    public double lastMeasuredRpm() {
        return lastMeasured;
    }

    public double targetRpm() {
        return rpm;
    }

    public double targetHood() {
        return hoodDeg;
    }

    public boolean ready() {
        return ready;
    }

    public boolean feeding() {
        return feed.feeding();
    }

    public boolean volleyLatched() {
        return volleyLatched;
    }

    public int completedPulses() {
        return feed.completed();
    }

    public String status() {
        return status;
    }

    /**
     * Tuning measurements: time from spin command to first ready; last post-pulse RPM dip and recovery time; achieved feed timing.
     */
    public double spinUpS() {
        return spinUpS;
    }

    public double lastDipRpm() {
        return dipRpm;
    }

    public double lastRecoveryS() {
        return recoveryS;
    }

    public double lastOnS() {
        return feed.lastOnS();
    }

    public double lastOffS() {
        return feed.lastOffS();
    }

    public double lastVolleyS() {
        return feed.volleyS();
    }

    private void feedPower(double x) {
        if (feeder != null && x != lastFeed) {
            feeder.setPower(x);
            lastFeed = x;
        }
    }

    private void applyGains() {
        double fEff = VOLTAGE_COMP_F && Double.isFinite(voltage) && voltage > 6 ? KF * NOMINAL_VOLTAGE / voltage : KF;
        boolean pid = !gainsApplied || p != KP || i != KI || d != KD;
        boolean fChange = !Double.isFinite(f) || Math.abs(fEff - f) > Math.max(1e-9, F_UPDATE_FRACTION * Math.abs(f));
        if (pid || fChange) {
            flywheel.setVelocityPIDFCoefficients(KP, KI, KD, fEff);
            p = KP;
            i = KI;
            d = KD;
            f = fEff;
            gainsApplied = true;
            if (pid) inTol = 0; // voltage-driven F updates do not reset readiness
        }
    }

    private void commandWheel(double target, long now) {
        if (target <= 0) {
            idle();
            return;
        }
        if (coasting) {
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            coasting = false;
            lastTps = Double.NaN;
            gainsApplied = false;
        }
        if (!(lastTps > 0)) {
            spinStart = now;
            spinUpS = Double.NaN;
        }
        applyGains();
        double tps = target * TICKS_PER_FLYWHEEL_REV / 60;
        if (tps != lastTps) {
            flywheel.setVelocity(tps);
            lastTps = tps;
        }
    }

    /**
     * Idle: coast (velocity loop off, FLOAT) or velocity 0. Writes only on transition.
     */
    private void idle() {
        if (COAST_IDLE || coasting) {
            if (!coasting) {
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                flywheel.setPower(0);
                coasting = true;
            }
        } else if (lastTps != 0) {
            flywheel.setVelocity(0);
        }
        lastTps = 0;
    }

    private void clearSetpoints() {
        rpm = 0;
        hoodDeg = settleAnchor = Double.NaN;
        inTol = spinDownUntil = 0;
        ready = false;
        volleyLatched = false;
        tracking = false;
    }

    /**
     * Calibration OpMode: one pulse per trigger press, pollen PRECISION timing.
     */
    public void update(ShotSolver.Solution s, boolean allowSpin, boolean aimReady, boolean request, long now) {
        update(s, allowSpin, aimReady, request, now, 1, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
    }

    public void update(ShotSolver.Solution s, boolean allowSpin, boolean aimReady, boolean request, long now, int volley) {
        update(s, allowSpin, aimReady, request, now, volley, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
    }

    /**
     * Auto-shot: spin and feed from this loop's ShotPipeline result. fireHeld = the driver's shoot button (or Auto's request).
     */
    public void update(ShotPipeline.Result r, boolean fireHeld, long now, int volley, FeedProfile prof) {
        update(r.shot, r.allowSpin, r.feedReady, fireHeld, now, volley, prof);
    }

    /**
     * @param allowSpin arming intent (X held, pose/field authorized). False = disarm with abort spin-down.
     * @param aimReady  all non-launcher feed gates (trajectory, heading, motion, cell)
     * @param request   trigger held
     */
    public void update(ShotSolver.Solution s, boolean allowSpin, boolean aimReady, boolean request, long now, int volley, FeedProfile prof) {
        // 1) Hard faults: independent of shot validity and of aim/vision settings.
        if (!SHOOTER_VERIFIED || !launcherValid() || (KP == 0 && KF == 0) || prof == null) {
            stop();
            status = "spin inhibited (launcher config)";
            return;
        }
        boolean feedSafe = FEEDER_VERIFIED && feeder != null;
        double loop = FEED_END_EARLY ? loopS : 0;
        dipTol = prof.rpmTol;
        // 2) Disarm: cancel feeding; an interrupted pulse keeps the wheel spinning briefly so a ball clears.
        if (!allowSpin) {
            boolean wasFeeding = feed.feeding();
            feed.cancel(now);
            feedPower(0);
            ready = false;
            inTol = 0;
            volleyLatched = false;
            if (wasFeeding) spinDownUntil = now + (long) (ABORT_SPIN_S * 1e9);
            if (rpm > 0 && now < spinDownUntil) {
                commandWheel(rpm, now);
                status = "pulse aborted; clearing";
                return;
            }
            clearSetpoints();
            idle();
            status = "disarmed";
            return;
        }
        // 3) An initiated pulse always completes unless trigger/interlock drops.
        if (feed.feeding()) {
            if (feed.step(now, request, feedSafe, false, volley, prof.pulseS, prof.offS, loop)) {
                feedPower(pulsePower);
                ready = false;
                status = "feeding (latched)";
                return;
            }
            feedPower(0);
            inTol = 0;
            pulseEnd = now;
            tracking = true;
            dipMin = Double.POSITIVE_INFINITY;
        }
        if (volleyLatched && (!request || (!feed.feeding() && feed.completed() >= volley)))
            volleyLatched = false;
        String invalid = rejectReason(s);
        boolean valid = invalid == null;
        // 4) No valid shot: never feed; keep the wheel spinning while armed.
        if (!valid && !volleyLatched) {
            ready = false;
            inTol = 0;
            feed.step(now, request, feedSafe, false, volley, prof.pulseS, prof.offS, loop);
            feedPower(0);
            if (rpm <= 0 && PRESPIN_RPM > 0)
                rpm = PRESPIN_RPM; // armed: hold the last valid RPM, or prespin before the first
            commandWheel(rpm, now);
            if (tracking) trackDip(now, measuredRpm());
            status = (rpm > 0 ? "holding spin; " : "idle; ") + invalid;
            return;
        }
        // 5) Setpoints (frozen while a RAPID volley is latched).
        if (!volleyLatched) {
            if (Math.abs(rpm - s.rpm) > RPM_DEADBAND || rpm == 0) rpm = s.rpm;
            if (!Double.isFinite(hoodDeg) || Math.abs(s.hood - hoodDeg) > HOOD_DEADBAND) {
                hoodDeg = s.hood;
                // Tiny SOTM changes need not reset the timer each loop; large cumulative changes do. Timed estimate, no servo feedback.
                if (!Double.isFinite(settleAnchor) || Math.abs(hoodDeg - settleAnchor) >= HOOD_SETTLE_STEP) {
                    hoodChanged = now;
                    settleAnchor = hoodDeg;
                }
                if (hood != null) hood.setPosition(hoodMap.get(hoodDeg));
            }
        }
        commandWheel(rpm, now);
        // 6) Readiness. RAPID follow-on pulses use a wider under-speed window and skip the stable-time wait.
        double measured = measuredRpm();
        boolean followOn = prof.mode == FireMode.RAPID && !feed.firstOfVolley();
        double under = followOn ? Math.max(prof.rpmTol, prof.followRpmDrop) : prof.rpmTol;
        boolean rpmOk = within(measured, rpm, prof.rpmTol, under) && (volleyLatched || !valid || within(measured, s.rpm, prof.rpmTol, under));
        boolean strictOk = within(measured, rpm, prof.rpmTol, prof.rpmTol);
        if (!strictOk) inTol = 0;
        else if (inTol == 0) inTol = now;
        if (strictOk && Double.isNaN(spinUpS) && spinStart != 0) spinUpS = (now - spinStart) * 1e-9;
        trackDip(now, measured);
        boolean stable = followOn ? rpmOk : inTol != 0 && now - inTol >= prof.readyS * 1e9 && rpmOk;
        boolean hoodOk = (volleyLatched || !valid || Math.abs(s.hood - hoodDeg) <= HOOD_READY_TOL) && now - hoodChanged >= HOOD_SETTLE_S * 1e9;
        ready = stable && hoodOk && !feed.recovering(now);
        // 7) Feed.
        if (feed.step(now, request, feedSafe, ready && aimReady, volley, prof.pulseS, prof.offS, loop)) {
            pulsePower = FEED_DIRECTION * FEED_POWER;
            feedPower(pulsePower);
            inTol = 0;
            ready = false;
            status = "feeding (latched)";
            if (prof.latchVolley) volleyLatched = true;
        } else {
            feedPower(0);
            status = !rpmOk ? "RPM error" : !hoodOk ? "hood settling" : feed.recovering(now) ? "feeder off-time" : !ready ? "RPM stable hold" : !aimReady ? "aim gate" : !feedSafe ? "feeder unverified" : feed.completed() >= volley ? "volley complete; release RT" : "ready";
        }
    }

    /**
     * Null when the setpoint is usable by this hardware, otherwise the reason (shown in status).
     */
    private String rejectReason(ShotSolver.Solution s) {
        if (s == null) return "no shot";
        if (!s.valid) return s.reason == null ? "invalid shot" : s.reason;
        if (!Double.isFinite(s.rpm) || s.rpm < MIN_RPM || s.rpm > MAX_RPM)
            return "RPM outside MIN_RPM..MAX_RPM";
        if (!Double.isFinite(s.hood) || s.hood < HOOD_MIN || s.hood > HOOD_MAX)
            return "hood outside HOOD_MIN..HOOD_MAX";
        if (hood == null && Math.abs(s.hood - FIXED_HOOD_DEG) >= .01)
            return "profile hood != FIXED_HOOD_DEG";
        return null;
    }

    private static boolean within(double measured, double target, double over, double under) {
        return Double.isFinite(measured) && measured - target <= over && target - measured <= under;
    }

    private void trackDip(long now, double m) {
        if (!tracking || !(rpm > 0)) return;
        if (Double.isFinite(m)) dipMin = Math.min(dipMin, m);
        if (Double.isFinite(m) && Math.abs(m - rpm) <= dipTol && now > pulseEnd) {
            dipRpm = rpm - dipMin;
            recoveryS = (now - pulseEnd) * 1e-9;
            tracking = false;
        }
    }

    /**
     * Manual mode (driver-set speed, FieldC behaviour): spin while spin is true; run the feeder continuously
     * while feedHeld once the wheel is above MANUAL_FEED_MIN_RPM. No solver, aim or calibration gates.
     * Hard faults still apply. Releasing spin goes through the normal disarm path, so an auto pulse that was
     * interrupted still gets its ABORT_SPIN_S spin-down.
     */
    public void updateManual(double rpmTarget, boolean spin, boolean feedHeld, long now) {
        if (!SHOOTER_VERIFIED || !launcherValid() || (KP == 0 && KF == 0)) {
            stop();
            status = "spin inhibited (launcher config)";
            return;
        }
        if (!spin || !(rpmTarget >= MIN_RPM)) {
            update(null, false, false, false, now, 1, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
            status = "manual: " + status;
            return;
        }
        if (feed.feeding() || volleyLatched) {
            feed.cancel(now);
            volleyLatched = false;
        } // leaving auto mode
        ready = false;
        inTol = 0;
        spinDownUntil = 0;
        rpm = Math.min(rpmTarget, MAX_RPM);
        commandWheel(rpm, now);
        double m = measuredRpm();
        boolean feedSafe = FEEDER_VERIFIED && feeder != null;
        boolean feeding = feedHeld && feedSafe && Double.isFinite(m) && m >= MANUAL_FEED_MIN_RPM;
        feedPower(feeding ? FEED_DIRECTION * FEED_POWER : 0);
        status = feeding ? "manual: feeding" : feedHeld && !feedSafe ? "manual: feeder unverified" : feedHeld ? "manual: waiting for wheel" : "manual: spinning";
    }

    /**
     * Keep spinning but drop readiness and feeding (ball/mode/profile change).
     */
    public void resetReadiness(long now) {
        feed.cancel(now);
        feedPower(0);
        inTol = 0;
        ready = false;
        volleyLatched = false;
        status = "profile changed";
    }

    /**
     * Hard stop: OpMode stop, faults.
     */
    public void stop() {
        feedPower(0);
        feed.cancel(System.nanoTime());
        clearSetpoints();
        idle();
        status = "idle";
    }
}
