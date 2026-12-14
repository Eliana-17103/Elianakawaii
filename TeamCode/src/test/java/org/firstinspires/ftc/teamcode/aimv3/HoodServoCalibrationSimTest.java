package org.firstinspires.ftc.teamcode.aimv3;

import org.junit.Test;

import static org.junit.Assert.*;

/**
 * Sims for the servo-position hood table and the no-TOF (stationary) solver path.
 */
public class HoodServoCalibrationSimTest {
    private static final double[] D = {30, 50, 70, 90}, RPM = {2400, 2800, 3300, 3900}, HOOD = {.10, .20, .32, .45};
    /** Blue nominal cell = the calibration OpMode's hive point (84.758, 88.444). */
    private static final HiveGeometry.Cell BLUE = new HiveGeometry.Cell(1, new Vec(84.758, 88.444, RobotConfig.OPENING_Z));

    private static Calibration table(double[] tof) {
        return new Calibration(Calibration.Mode.BOTH, RobotConfig.OPENING_Z, RobotConfig.SHOOTER.z, D, HOOD, RPM, tof);
    }

    private static ShotSolver.State still(double x, double y, double headingDeg) {
        return new ShotSolver.State(new Vec(x, y, 0), Math.toRadians(headingDeg), new Vec(0, 0, 0), 0);
    }

    /** Facing the blue hive with the launcher EXIT (SHOOTER.x ahead of center) exactly dist inches from the opening. */
    private static ShotSolver.State exitAt(double dist) {
        return still(84.758, 88.444 + dist + RobotConfig.SHOOTER.x, -90);
    }

    @Test
    public void servoPositionsAccepted_degreesRejected() {
        Calibration c = table(null);
        assertFalse(c.hasTof());
        assertEquals(.32, c.hood.get(70), 1e-9);
        try {
            new Calibration(Calibration.Mode.BOTH, RobotConfig.OPENING_Z, RobotConfig.SHOOTER.z, D, new double[]{65, 60, 55, 50}, RPM, null);
            fail("hood in degrees must be rejected");
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("hood servo"));
        }
    }

    @Test
    public void hoodLimitsAreTheMeasuredServoTravel() {
        assertEquals(.030, RobotConfig.HOOD_MIN, 1e-12);
        assertEquals(.480, RobotConfig.HOOD_MAX, 1e-12);
    }

    @Test
    public void emptyPasteTableGivesNullWithReason() {
        assertNull(Calibration.get(Calibration.Ball.NECTAR, Calibration.Mode.BOTH));
        assertTrue(Calibration.lastError(), Calibration.lastError().contains("no NECTAR table"));
    }

    /** The measured POLLEN table (2026-12-11) builds, keeps its points, and is monotone between them. */
    @Test
    public void pollenTableLoads() {
        Calibration c = Calibration.get(Calibration.Ball.POLLEN, Calibration.Mode.BOTH);
        assertNotNull(Calibration.lastError(), c);
        assertEquals(21.7, c.rpm.minDistance(), 1e-9);
        assertEquals(70.65, c.rpm.maxDistance(), 1e-9);
        assertEquals(2360, c.rpm.get(46.02), 1e-9);
        assertEquals(.29, c.hood.get(46.02), 1e-9);
        double lastRpm = 0, lastHood = 0;
        for (double d = 21.7; d <= 70.65; d += .25) {
            assertTrue("rpm monotone at " + d, c.rpm.get(d) >= lastRpm - 1e-9);
            assertTrue("hood monotone at " + d, c.hood.get(d) >= lastHood - 1e-12);
            lastRpm = c.rpm.get(d);
            lastHood = c.hood.get(d);
        }
    }

    /** Robot pushed straight back from the hive at several distances: valid shot, exact table values, aimed at the hive. */
    @Test
    public void stationaryShotReadsTableAtOdometryDistance() {
        Calibration c = table(null);
        for (double dist : new double[]{30, 41.5, 63, 90}) {
            ShotSolver.Solution s = ShotSolver.solve(exitAt(dist), BLUE, c, RobotConfig.NECTAR_RADIUS, false);
            assertTrue("at " + dist + ": " + s.reason, s.valid);
            assertEquals(dist, s.distance, 1e-6);
            assertEquals(c.rpm.get(dist), s.rpm, 1e-9);
            assertEquals(c.hood.get(dist), s.hood, 1e-9);
            assertEquals("aim heading", -Math.PI / 2, s.heading, 1e-9);
            assertEquals("already facing the hive", 0, s.error, 1e-9);
            assertTrue(Double.isNaN(s.tof));
        }
    }

    @Test
    public void offAxisRobotStillAimsAtHive() {
        double saved = RobotConfig.Tuning.AIM_DEPTH_IN;
        RobotConfig.Tuning.AIM_DEPTH_IN = 0; // aim at the opening center itself
        try {
            ShotSolver.Solution s = ShotSolver.solve(still(60, 130, 0), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
            assertTrue(s.reason, s.valid);
            double expected = Math.atan2(88.444 - 130, 84.758 - 60);
            assertEquals(expected, s.heading, 1e-9);
            assertEquals(Math.hypot(84.758 - 60, 88.444 - 130) - RobotConfig.SHOOTER.x, s.distance, 1e-6);
        } finally {
            RobotConfig.Tuning.AIM_DEPTH_IN = saved;
        }
    }

    @Test
    public void depthAimShiftsTowardRobotSideOnlyWhenOffAxis() {
        double saved = RobotConfig.Tuning.AIM_DEPTH_IN;
        RobotConfig.Tuning.AIM_DEPTH_IN = 5;
        try {
            // 41.56 in in front, 24.76 in to the side: crossing shifts 24.76 * 5 / 46.56 = 2.66 in toward the robot.
            ShotSolver.Solution s = ShotSolver.solve(still(60, 130, 0), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
            assertTrue(s.reason, s.valid);
            assertEquals(84.758 - 24.758 * 5 / (130 - 88.444 + 5), s.entry.x, .02);
            assertEquals(88.444, s.entry.y, 1e-6);
            // Straight on: unchanged.
            ShotSolver.Solution straight = ShotSolver.solve(still(84.758, 130, -90), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
            assertEquals(84.758, straight.entry.x, 1e-6);
        } finally {
            RobotConfig.Tuning.AIM_DEPTH_IN = saved;
        }
    }

    @Test
    public void outsideTableRangeIsRefusedNotExtrapolated() {
        ShotSolver.Solution far = ShotSolver.solve(exitAt(120), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
        assertFalse(far.valid);
        assertTrue(far.reason, far.reason.startsWith("outside calibrated range"));
        ShotSolver.Solution near = ShotSolver.solve(exitAt(10), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
        assertFalse(near.valid);
        ShotSolver.Solution justPast = ShotSolver.solve(exitAt(91), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
        assertFalse("1 in past the last point", justPast.valid);
        ShotSolver.Solution edge = ShotSolver.solve(exitAt(90.3), BLUE, table(null), RobotConfig.NECTAR_RADIUS, false);
        assertTrue("0.3 in past (odometry noise) is clamped to the last point", edge.valid);
        assertEquals(3900, edge.rpm, 1e-9);
    }

    @Test
    public void sotmRefusedWithoutTof() {
        ShotSolver.Solution s = ShotSolver.solve(still(84.758, 130, -90), BLUE, table(null), RobotConfig.NECTAR_RADIUS, true);
        assertFalse(s.valid);
        assertTrue(s.reason, s.reason.contains("TOF"));
        assertTrue("robot still turns toward the target", Double.isFinite(s.heading));
    }

    @Test
    public void tofColumnStillUsesFullModel() {
        Calibration c = table(new double[]{.55, .7, .85, 1.0});
        assertTrue(c.hasTof());
        ShotSolver.Solution s = ShotSolver.solve(still(84.758, 88.444 + 60, -90), BLUE, c, RobotConfig.NECTAR_RADIUS, false);
        assertFalse("the TOF path must not report the no-TOF reason", "ok (no TOF model)".equals(s.reason));
    }
}
