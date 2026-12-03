package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class PossessionDetectorTest {
    private static final double DT = .02;
    private PossessionDetector d;

    @Before
    public void setUp() {
        TestDefaults.apply();
        d = new PossessionDetector();
        d.reset();
    }

    private boolean run(double amps, double seconds) {
        boolean done = false;
        for (double t = 0; t < seconds - 1e-9; t += DT) done = d.update(amps, DT);
        return done;
    }

    @Test
    public void startupSurgeIsIgnored() {
        assertFalse(run(5, .28)); // big surge inside CURRENT_IGNORE_S
    }

    @Test
    public void currentSpikeConfirms() {
        assertFalse(run(1.0, 1.0)); // steady free-running baseline
        assertTrue(run(2.5, .1));
        assertEquals(PossessionDetector.Reason.CURRENT, d.reason());
    }

    @Test
    public void shortGlitchDoesNotConfirm() {
        run(1.0, 1.0);
        assertFalse(d.update(3, DT)); // 20 ms < CURRENT_SPIKE_S
        assertFalse(run(1.0, .2));
    }

    @Test
    public void timerFallbackAlwaysConfirmsAtTheBall() {
        assertFalse(run(1.0, 1.0));
        d.atBall();
        assertFalse(run(1.0, .4));
        assertTrue(run(1.0, .12));
        assertEquals(PossessionDetector.Reason.TIMER, d.reason());
    }

    @Test
    public void timerWorksWithNoCurrentSensor() {
        d.atBall();
        assertTrue(run(Double.NaN, .52));
    }

    @Test
    public void currentDisabledUsesTimerOnly() {
        TrackingConstants.USE_CURRENT = false;
        assertFalse(run(1.0, .5));
        assertFalse(run(9.0, .5));
        d.atBall();
        assertTrue(run(9.0, .52));
        assertEquals(PossessionDetector.Reason.TIMER, d.reason());
    }
}
