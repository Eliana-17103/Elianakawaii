package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

public class BallProjectorTest {
    private static final double EPS = 1e-6;

    @Before
    public void setUp() {
        TestDefaults.apply();
        CAMERA_MOUNT_HEADING_OFFSET = 0; // launcher side
        CAMERA_HEIGHT_INCHES = 10;
        CAMERA_PITCH_DEGREES = -20;
        CAMERA_FORWARD_INCHES = 0;
        CAMERA_LEFT_INCHES = 0;
    }

    @Test
    public void crosshairHitsFloorAtPitchDistance() {
        double drop = CAMERA_HEIGHT_INCHES - pieceRadius();
        double expected = drop / Math.tan(Math.toRadians(20));
        double[] p = BallProjector.project(0, 0, 0, 0, 0);
        assertNotNull(p);
        assertEquals(expected, p[0], 1e-6);
        assertEquals(0, p[1], EPS);
        assertEquals(expected, p[2], 1e-6);
    }

    @Test
    public void positiveTxIsToTheRight() {
        double[] p = BallProjector.project(10, 0, 0, 0, 0);
        assertNotNull(p);
        assertTrue("right of the camera = negative left", p[1] < 0);
    }

    @Test
    public void aboveHorizonReturnsNull() {
        assertNull(BallProjector.project(0, 25, 0, 0, 0)); // pitch -20 + ty 25 = looking up
    }

    @Test
    public void intakeSideMountLooksBackward() {
        CAMERA_MOUNT_HEADING_OFFSET = 180;
        double[] p = BallProjector.project(0, 0, 0, 0, 0);
        assertNotNull(p);
        assertTrue(p[0] < 0);
        assertEquals(0, p[1], 1e-6);
    }

    @Test
    public void robotPoseRotatesAndTranslates() {
        // Robot at (72, 72) facing +Y: a ball straight ahead is at higher Y.
        double[] rel = BallProjector.project(0, 0, 0, 0, 0);
        double[] p = BallProjector.project(0, 0, 72, 72, Math.PI / 2);
        assertNotNull(p);
        assertEquals(72, p[0], 1e-6);
        assertEquals(72 + rel[0], p[1], 1e-6);
    }

    @Test
    public void expectedIsInverseOfProject() {
        CAMERA_MOUNT_HEADING_OFFSET = 180;
        CAMERA_FORWARD_INCHES = -8;
        CAMERA_LEFT_INCHES = 2;
        for (double tx : new double[]{-20, -5, 0, 7, 22}) {
            for (double ty : new double[]{-15, -5, 0, 10}) {
                double[] p = BallProjector.project(tx, ty, 50, 40, 0.7);
                if (p == null) continue;
                double[] e = BallProjector.expected(p[0], p[1], 50, 40, 0.7);
                assertNotNull(e);
                assertEquals("tx", tx, e[0], 1e-6);
                assertEquals("ty", ty, e[1], 1e-6);
            }
        }
    }

    @Test
    public void shouldSeeRespectsFieldOfView() {
        double[] ahead = BallProjector.project(0, 0, 72, 72, 0);
        assertTrue(BallProjector.shouldSee(ahead[0], ahead[1], 72, 72, 0));
        assertFalse("behind the camera", BallProjector.shouldSee(72 - 30, 72, 72, 72, 0));
        assertFalse("far to the side", BallProjector.shouldSee(80, 72 + 40, 72, 72, 0));
    }
}
