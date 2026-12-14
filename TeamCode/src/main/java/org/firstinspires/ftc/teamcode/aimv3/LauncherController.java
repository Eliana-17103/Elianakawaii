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
    private final DcMotorEx flywheel;
    private final Servo hood;
    private final DcMotor feeder;
    private final FeedSequencer feed = new FeedSequencer();
    private double rpm, hoodDeg = Double.NaN, settleAnchor = Double.NaN, kpCoeff, kiCoeff, kdCoeff, kfCoeff = Double.NaN;
    private double pulsePower, lastTps = Double.NaN, lastFeed = Double.NaN, voltage = Double.NaN, loopSeconds;
    private double lastHoodPos = Double.NaN; // last servo position actually commanded (auto or manual)
    private long inTol, hoodChanged, spinDownUntil, spinStart, pulseEnd;
    private boolean ready, gainsApplied, coasting, volleyLatched, tracking;
    private boolean streaming; // CONTINUOUS_FEED: transfer running nonstop while the shoot button is held
    private double lastMeasured = Double.NaN, spinUpS = Double.NaN, dipRpm = Double.NaN, recoveryS = Double.NaN, dipMin, dipTol = RPM_TOL;
    private String status = "idle";

    public LauncherController(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        hood = HOOD_FIXED_HARDWARE ? null : hardwareMap.get(Servo.class, HOOD);
        // Feeder may be absent while tuning only the flywheel.
        feeder = FEEDER_VERIFIED ? hardwareMap.get(DcMotor.class, FEEDER) : hardwareMap.tryGet(DcMotor.class, FEEDER);
        flywheel.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (SHOOTER_VERIFIED && (!Double.isFinite(TICKS_PER_FLYWHEEL_REV) || TICKS_PER_FLYWHEEL_REV <= 0 || !launcherValid() || (KP == 0 && KF == 0)))
            throw new IllegalArgumentException("Set measured encoder ratio and tuned PIDF first");
        // Hood values are raw servo positions (no degree map); every write goes through clampHoodServo().
        if (SHOOTER_VERIFIED && hood == null && !(FIXED_HOOD_POS >= HOOD_MIN && FIXED_HOOD_POS <= HOOD_MAX))
            throw new IllegalArgumentException("FIXED_HOOD_POS outside HOOD_MIN..HOOD_MAX");
        stop();
    }

    /**
     * A valid setpoint for presets, calibration and Autonomous (no solver involved).
     */
    public static ShotSolver.Solution setpoint(double rpm, double hoodServo) {
        ShotSolver.Solution solution = new ShotSolver.Solution();
        solution.rpm = rpm;
        solution.hood = hoodServo;
        solution.valid = true;
        solution.reason = "setpoint";
        return solution;
    }

    /**
     * Optional inputs. Voltage is used only when VOLTAGE_COMP_F; loop period only when FEED_END_EARLY.
     */
    public void setBatteryVoltage(double batteryVoltage) {
        voltage = batteryVoltage;
    }

    public void setLoopPeriod(double loopPeriodSec) {
        loopSeconds = Double.isFinite(loopPeriodSec) && loopPeriodSec > 0 && loopPeriodSec < .2 ? loopPeriodSec : 0;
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

    /** Auto-shot hood setpoint (servo position), NaN when none. */
    public double targetHood() {
        return hoodDeg;
    }

    /** Last hood servo position actually commanded (auto or manual), NaN before the first. */
    public double hoodPosition() {
        return lastHoodPos;
    }

    /**
     * Manual hood (TeleOp manual mode, calibration). Clamped to the measured travel. Returns false when this controller
     * has no hood servo or a pulse/volley is in progress. The next auto-shot setpoint re-commands the hood and restarts
     * the settle timer, so a manual move can never leave auto-shot believing the hood is somewhere else.
     */
    public boolean setHoodManual(double position) {
        double p = clampHoodServo(position);
        if (hood == null || !Double.isFinite(p) || feed.feeding() || volleyLatched) return false;
        hood.setPosition(p);
        lastHoodPos = p;
        hoodDeg = settleAnchor = Double.NaN;
        return true;
    }

    public boolean ready() {
        return ready;
    }

    /** A timed pulse is running, or (CONTINUOUS_FEED) the transfer is streaming balls. */
    public boolean feeding() {
        return feed.feeding() || streaming;
    }

    /**
     * True while the transfer motor is actually powered (auto-shot pulses or manual feed).
     */
    public boolean transferRunning() {
        return Math.abs(lastFeed) > 0; // NaN (never set) -> false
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

    private void feedPower(double power) {
        if (feeder != null && power != lastFeed) {
            feeder.setPower(power);
            lastFeed = power;
        }
    }

    private void applyGains() {
        double effectiveKf = VOLTAGE_COMP_F && Double.isFinite(voltage) && voltage > 6 ? KF * NOMINAL_VOLTAGE / voltage : KF;
        boolean pidChange = !gainsApplied || kpCoeff != KP || kiCoeff != KI || kdCoeff != KD;
        boolean kfChange = !Double.isFinite(kfCoeff) || Math.abs(effectiveKf - kfCoeff) > Math.max(1e-9, F_UPDATE_FRACTION * Math.abs(kfCoeff));
        if (pidChange || kfChange) {
            flywheel.setVelocityPIDFCoefficients(KP, KI, KD, effectiveKf);
            kpCoeff = KP;
            kiCoeff = KI;
            kdCoeff = KD;
            kfCoeff = effectiveKf;
            gainsApplied = true;
            if (pidChange) inTol = 0; // voltage-driven F updates do not reset readiness
        }
    }

    private void commandWheel(double targetRpmVal, long nowNs) {
        if (targetRpmVal <= 0) {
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
            spinStart = nowNs;
            spinUpS = Double.NaN;
        }
        applyGains();
        double tps = targetRpmVal * TICKS_PER_FLYWHEEL_REV / 60;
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
        streaming = false;
    }

    /**
     * Calibration OpMode: one pulse per trigger press, pollen PRECISION timing.
     */
    public void update(ShotSolver.Solution solution, boolean allowSpin, boolean aimReady, boolean request, long nowNs) {
        update(solution, allowSpin, aimReady, request, nowNs, 1, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
    }

    public void update(ShotSolver.Solution solution, boolean allowSpin, boolean aimReady, boolean request, long nowNs, int volley) {
        update(solution, allowSpin, aimReady, request, nowNs, volley, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
    }

    /**
     * Auto-shot: spin and feed from this loop's ShotPipeline result. fireHeld = the driver's shoot button (or Auto's request).
     */
    public void update(ShotPipeline.Result pipelineResult, boolean fireHeld, long nowNs, int volley, FeedProfile profile) {
        update(pipelineResult.shot, pipelineResult.allowSpin, pipelineResult.feedReady, fireHeld, nowNs, volley, profile);
    }

    /**
     * @param allowSpin arming intent (X held, pose/field authorized). False = disarm with abort spin-down.
     * @param aimReady  all non-launcher feed gates (trajectory, heading, motion, cell)
     * @param request   trigger held
     */
    public void update(ShotSolver.Solution solution, boolean allowSpin, boolean aimReady, boolean request, long nowNs, int volley, FeedProfile profile) {
        // 1) Hard faults: independent of shot validity and of aim/vision settings.
        if (!SHOOTER_VERIFIED || !launcherValid() || (KP == 0 && KF == 0) || profile == null) {
            stop();
            status = "spin inhibited (launcher config)";
            return;
        }
        boolean feedSafe = FEEDER_VERIFIED && feeder != null;
        double loopTimeSec = FEED_END_EARLY ? loopSeconds : 0;
        dipTol = profile.rpmTol;
        // 2) Disarm: cancel feeding; an interrupted pulse keeps the wheel spinning briefly so a ball clears.
        if (!allowSpin) {
            boolean wasFeeding = feed.feeding() || streaming;
            feed.cancel(nowNs);
            feedPower(0);
            streaming = false;
            ready = false;
            inTol = 0;
            volleyLatched = false;
            if (wasFeeding) spinDownUntil = nowNs + (long) (ABORT_SPIN_S * 1e9);
            if (rpm > 0 && nowNs < spinDownUntil) {
                commandWheel(rpm, nowNs);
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
            if (feed.step(nowNs, request, feedSafe, false, volley, profile.pulseS, profile.offS, loopTimeSec)) {
                feedPower(pulsePower);
                ready = false;
                status = "feeding (latched)";
                return;
            }
            feedPower(0);
            inTol = 0;
            pulseEnd = nowNs;
            tracking = true;
            dipMin = Double.POSITIVE_INFINITY;
        }
        if (volleyLatched && (!request || (!feed.feeding() && feed.completed() >= volley)))
            volleyLatched = false;
        String invalid = rejectReason(solution);
        boolean valid = invalid == null;
        // 4) No valid shot: never feed; keep the wheel spinning while armed.
        if (!valid && !volleyLatched) {
            ready = false;
            inTol = 0;
            streaming = false; // invalid shot (e.g. out of calibrated range): stop the transfer, re-gate the next shot
            feed.step(nowNs, request, feedSafe, false, volley, profile.pulseS, profile.offS, loopTimeSec);
            feedPower(0);
            if (rpm <= 0 && PRESPIN_RPM > 0)
                rpm = PRESPIN_RPM; // armed: hold the last valid RPM, or prespin before the first
            commandWheel(rpm, nowNs);
            if (tracking) trackDip(nowNs, measuredRpm());
            status = (rpm > 0 ? "holding spin; " : "idle; ") + invalid;
            return;
        }
        // 5) Setpoints (frozen while a RAPID volley is latched).
        if (!volleyLatched) {
            if (Math.abs(rpm - solution.rpm) > RPM_DEADBAND || rpm == 0) rpm = solution.rpm;
            if (!Double.isFinite(hoodDeg) || Math.abs(solution.hood - hoodDeg) > HOOD_DEADBAND) {
                hoodDeg = solution.hood;
                // Tiny SOTM changes need not reset the timer each loop; large cumulative changes do. Timed estimate, no servo feedback.
                if (!Double.isFinite(settleAnchor) || Math.abs(hoodDeg - settleAnchor) >= HOOD_SETTLE_STEP) {
                    hoodChanged = nowNs;
                    settleAnchor = hoodDeg;
                }
                if (hood != null) {
                    double servoPos = clampHoodServo(hoodDeg); // hood is a servo position; hard travel limits
                    if (Double.isFinite(servoPos)) {
                        hood.setPosition(servoPos);
                        lastHoodPos = servoPos;
                    }
                }
            }
        }
        commandWheel(rpm, nowNs);
        // 6) Readiness. RAPID follow-on pulses use a wider under-speed window and skip the stable-time wait.
        double measured = measuredRpm();
        boolean followOn = profile.mode == FireMode.RAPID && !feed.firstOfVolley();
        double under = followOn ? Math.max(profile.rpmTol, profile.followRpmDrop) : profile.rpmTol;
        boolean rpmOk = within(measured, rpm, profile.rpmTol, under) && (volleyLatched || !valid || within(measured, solution.rpm, profile.rpmTol, under));
        boolean strictOk = within(measured, rpm, profile.rpmTol, profile.rpmTol);
        if (!strictOk) inTol = 0;
        else if (inTol == 0) inTol = nowNs;
        if (strictOk && Double.isNaN(spinUpS) && spinStart != 0) spinUpS = (nowNs - spinStart) * 1e-9;
        trackDip(nowNs, measured);
        boolean stable = followOn ? rpmOk : inTol != 0 && nowNs - inTol >= profile.readyS * 1e9 && rpmOk;
        boolean hoodOk = (volleyLatched || !valid || Math.abs(solution.hood - hoodDeg) <= HOOD_READY_TOL) && nowNs - hoodChanged >= HOOD_SETTLE_S * 1e9;
        ready = stable && hoodOk && !feed.recovering(nowNs);
        // 7a) Continuous feed: the first ball waits for every gate; after that the transfer runs nonstop while the
        // button is held (RPM/hood keep tracking the distance, RPM dips between balls do not stop it).
        if (CONTINUOUS_FEED) {
            feed.cancel(nowNs); // no timed pulses in this mode
            if (!request || !feedSafe) streaming = false;
            else if (!streaming && ready && aimReady) streaming = true;
            if (streaming) {
                feedPower(FEED_DIRECTION * FEED_POWER);
                status = "feeding (continuous; release to stop)";
            } else {
                feedPower(0);
                status = !rpmOk ? "RPM error" : !hoodOk ? "hood settling" : !ready ? "RPM stable hold" : !aimReady ? "aim gate"
                        : !feedSafe ? "feeder unverified" : request ? "ready" : "ready (hold shoot)";
            }
            return;
        }
        // 7) Feed (timed pulses).
        if (feed.step(nowNs, request, feedSafe, ready && aimReady, volley, profile.pulseS, profile.offS, loopTimeSec)) {
            pulsePower = FEED_DIRECTION * FEED_POWER;
            feedPower(pulsePower);
            inTol = 0;
            ready = false;
            status = "feeding (latched)";
            if (profile.latchVolley) volleyLatched = true;
        } else {
            feedPower(0);
            status = !rpmOk ? "RPM error" : !hoodOk ? "hood settling" : feed.recovering(nowNs) ? "feeder off-time" : !ready ? "RPM stable hold" : !aimReady ? "aim gate" : !feedSafe ? "feeder unverified" : feed.completed() >= volley ? "volley complete; release RT" : "ready";
        }
    }

    /**
     * Null when the setpoint is usable by this hardware, otherwise the reason (shown in status).
     */
    private String rejectReason(ShotSolver.Solution solution) {
        if (solution == null) return "no shot";
        if (!solution.valid) return solution.reason == null ? "invalid shot" : solution.reason;
        if (!Double.isFinite(solution.rpm) || solution.rpm < MIN_RPM || solution.rpm > MAX_RPM)
            return "RPM outside MIN_RPM..MAX_RPM";
        if (!Double.isFinite(solution.hood) || solution.hood < HOOD_MIN || solution.hood > HOOD_MAX)
            return "hood outside HOOD_MIN..HOOD_MAX";
        if (hood == null && Math.abs(solution.hood - FIXED_HOOD_POS) > HOOD_READY_TOL)
            return "profile hood != FIXED_HOOD_POS";
        return null;
    }

    private static boolean within(double measuredRpmVal, double targetRpmVal, double overTol, double underTol) {
        return Double.isFinite(measuredRpmVal) && measuredRpmVal - targetRpmVal <= overTol && targetRpmVal - measuredRpmVal <= underTol;
    }

    private void trackDip(long nowNs, double measuredRpmVal) {
        if (!tracking || !(rpm > 0)) return;
        if (Double.isFinite(measuredRpmVal)) dipMin = Math.min(dipMin, measuredRpmVal);
        if (Double.isFinite(measuredRpmVal) && Math.abs(measuredRpmVal - rpm) <= dipTol && nowNs > pulseEnd) {
            dipRpm = rpm - dipMin;
            recoveryS = (nowNs - pulseEnd) * 1e-9;
            tracking = false;
        }
    }

    /**
     * Manual mode (driver-set speed, FieldC behaviour): spin while spin is true; run the feeder continuously
     * while feedHeld once the wheel is above MANUAL_FEED_MIN_RPM. No solver, aim or calibration gates.
     * Hard faults still apply. Releasing spin goes through the normal disarm path, so an auto pulse that was
     * interrupted still gets its ABORT_SPIN_S spin-down.
     */
    public void updateManual(double rpmTarget, boolean spin, boolean feedHeld, long nowNs) {
        if (!SHOOTER_VERIFIED || !launcherValid() || (KP == 0 && KF == 0)) {
            stop();
            status = "spin inhibited (launcher config)";
            return;
        }
        if (!spin || !(rpmTarget >= MIN_RPM)) {
            update(null, false, false, false, nowNs, 1, FeedProfile.of(Calibration.Ball.POLLEN, FireMode.PRECISION));
            status = "manual: " + status;
            return;
        }
        if (feed.feeding() || volleyLatched || streaming) {
            feed.cancel(nowNs);
            volleyLatched = false;
            streaming = false;
        } // leaving auto mode
        ready = false;
        inTol = 0;
        spinDownUntil = 0;
        rpm = Math.min(rpmTarget, MAX_RPM);
        commandWheel(rpm, nowNs);
        double measured = measuredRpm();
        boolean feedSafe = FEEDER_VERIFIED && feeder != null;
        boolean feeding = feedHeld && feedSafe && Double.isFinite(measured) && measured >= MANUAL_FEED_MIN_RPM;
        feedPower(feeding ? FEED_DIRECTION * FEED_POWER : 0);
        status = feeding ? "manual: feeding" : feedHeld && !feedSafe ? "manual: feeder unverified" : feedHeld ? "manual: waiting for wheel" : "manual: spinning";
    }

    /**
     * Outtake: run the transfer BACKWARD (opposite of shooting) at |power| to clear balls out the intake side.
     * Cancels any pulse/stream/volley and drops readiness. The wheel keeps its current command (so manual spin
     * doesn't have to spin back up); with a bad launcher config the wheel idles but the transfer still reverses.
     * Call every loop instead of update()/updateManual() while outtaking.
     */
    public void outtake(double power, long nowNs) {
        feed.cancel(nowNs);
        volleyLatched = false;
        streaming = false;
        ready = false;
        inTol = 0;
        spinDownUntil = 0;
        if (!SHOOTER_VERIFIED || !launcherValid() || (KP == 0 && KF == 0)) {
            clearSetpoints();
            idle();
        } else commandWheel(rpm, nowNs);
        double p = Math.min(1, Math.abs(power));
        feedPower(feeder != null ? -FEED_DIRECTION * p : 0);
        status = feeder != null ? "outtake: transfer reversed" : "outtake: no feeder";
    }

    /**
     * Keep spinning but drop readiness and feeding (ball/mode/profile change).
     */
    public void resetReadiness(long nowNs) {
        feed.cancel(nowNs);
        feedPower(0);
        inTol = 0;
        ready = false;
        volleyLatched = false;
        streaming = false;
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
