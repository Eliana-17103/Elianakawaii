package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class ApproachPlannerTest {
    @Before
    public void setUp() {
        TestDefaults.apply();
    }

    @Test
    public void openFieldBallIsApproachedDirectlyIntakeFirst() {
        ApproachPlanner.Plan p = ApproachPlanner.plan(72, 100, 72, 60); // ball straight +Y of robot
        assertFalse(p.staged());
        assertEquals(0, p.dirX, 1e-9);
        assertEquals(1, p.dirY, 1e-9);
        // Intake (rear) faces +Y, so the launcher heading is -Y (-90 deg).
        assertEquals(-Math.PI / 2, p.heading, 1e-9);
        assertEquals(72, p.captureX, 1e-9);
        assertEquals(100 - (9 - 3), p.captureY, 1e-9);
        assertTrue(p.reachable);
        assertEquals(40 - 6, p.cost, 1e-9);
    }

    @Test
    public void wallBallIsStagedPerpendicular() {
        ApproachPlanner.Plan p = ApproachPlanner.plan(5, 72, 72, 72); // near the x = 0 wall
        assertTrue(p.staged());
        assertEquals(-1, p.dirX, 1e-9);
        assertEquals(0, p.dirY, 1e-9);
        assertEquals(5 + 22, p.stageX, 1e-9);
        assertEquals(72, p.stageY, 1e-9);
    }

    @Test
    public void cornerBallIsApproachedDiagonally() {
        ApproachPlanner.Plan p = ApproachPlanner.plan(139, 139, 72, 72);
        assertTrue(p.staged());
        assertEquals(Math.sqrt(.5), p.dirX, 1e-9);
        assertEquals(Math.sqrt(.5), p.dirY, 1e-9);
    }

    @Test
    public void captureNeverPutsTheFrameThroughTheWall() {
        double min = 18 / 2.0 + 1;
        ApproachPlanner.Plan p = ApproachPlanner.plan(1.4, 72, 72, 72); // ball touching the wall
        assertTrue(p.captureX >= min - 1e-9);
        assertTrue("clamped by 10 - 7.4 = 2.6 in, within slop", p.reachable);
    }

    @Test
    public void tooFarIntoTheWallIsUnreachable() {
        TrackingConstants.INTAKE_OVERDRIVE_IN = 8; // demand a deep swallow that the wall prevents
        ApproachPlanner.Plan p = ApproachPlanner.plan(1.4, 72, 72, 72);
        assertFalse(p.reachable);
    }

    @Test
    public void launcherSideIntakeOffsetWorksToo() {
        TrackingConstants.INTAKE_HEADING_OFFSET_DEG = 0;
        assertEquals(0, ApproachPlanner.intakeHeading(1, 0), 1e-9);
    }
}
