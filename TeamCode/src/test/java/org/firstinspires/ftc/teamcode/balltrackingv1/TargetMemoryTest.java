package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.Assert.*;

public class TargetMemoryTest {
    private TargetMemory memory;

    @Before
    public void setUp() {
        TestDefaults.apply();
        memory = new TargetMemory();
    }

    private static List<double[]> pts(double[]... p) {
        return Arrays.asList(p);
    }

    @Test
    public void repeatedSightingsMergeAndBecomeTrusted() {
        memory.update(pts(new double[]{50, 50}), null, .03);
        assertEquals(1, memory.targets().size());
        assertFalse(memory.targets().get(0).trusted());
        memory.update(pts(new double[]{52, 50}), null, .03);
        assertEquals(1, memory.targets().size());
        TargetMemory.Target t = memory.targets().get(0);
        assertTrue(t.trusted());
        assertTrue("blended toward the new sighting", t.x > 50 && t.x < 52);
    }

    @Test
    public void farSightingsAreSeparateBalls() {
        memory.update(pts(new double[]{50, 50}, new double[]{80, 80}), null, .03);
        assertEquals(2, memory.targets().size());
    }

    @Test
    public void oneSightingUpdatesOnlyOneBall() {
        memory.update(pts(new double[]{50, 50}, new double[]{55, 50}), null, .03); // 5" apart: two balls
        assertEquals(2, memory.targets().size());
        memory.update(pts(new double[]{52.4, 50}, new double[]{52.6, 50}), null, .03);
        assertEquals(2, memory.targets().size());
        for (TargetMemory.Target t : memory.targets()) assertEquals(2, t.hits);
    }

    @Test
    public void bumpedBallIsFollowed() {
        memory.update(pts(new double[]{50, 50}), null, .03);
        for (int i = 0; i < 10; i++) memory.update(pts(new double[]{56, 50}), null, .03);
        assertEquals(1, memory.targets().size());
        assertEquals(56, memory.targets().get(0).x, .1);
    }

    @Test
    public void missingWhileVisibleIsForgotten() {
        memory.update(pts(new double[]{50, 50}), null, .03);
        TargetMemory.Visibility always = (x, y) -> true;
        for (int i = 0; i < 10; i++) memory.update(Collections.<double[]>emptyList(), always, .05); // 0.5 s
        assertEquals(1, memory.targets().size());
        memory.update(Collections.<double[]>emptyList(), always, .15);
        assertEquals(0, memory.targets().size());
    }

    @Test
    public void outOfViewIsKept() {
        memory.update(pts(new double[]{50, 50}), null, .03);
        TargetMemory.Visibility never = (x, y) -> false;
        for (int i = 0; i < 100; i++) memory.update(Collections.<double[]>emptyList(), never, .05);
        assertEquals(1, memory.targets().size());
    }

    @Test
    public void bestSkipsUntrustedAndExhausted() {
        memory.update(pts(new double[]{10, 10}, new double[]{100, 100}), null, .03);
        assertNull("nothing trusted yet", memory.best(t -> t.distanceTo(0, 0)));
        memory.update(pts(new double[]{10, 10}, new double[]{100, 100}), null, .03);
        TargetMemory.Target best = memory.best(t -> t.distanceTo(0, 0));
        assertEquals(10, best.x, 1e-9);
        best.attempts = 2;
        assertEquals(100, memory.best(t -> t.distanceTo(0, 0)).x, 1e-9);
        assertNull(memory.best(t -> Double.NaN));
    }
}
