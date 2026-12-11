package org.firstinspires.ftc.teamcode.biobuzz;

import org.firstinspires.ftc.teamcode.aimv3.Vec;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.DRIVE_HEADING_OFFSET;

/**
 * Field-centric simulation: real FieldCentricMecanum.mix() powers -> mecanum kinematics -> field motion.
 * Model: the drive math's forward (FieldC motor frame) points DRIVE_HEADING_OFFSET from the robot front (Pedro front).
 */
public class FieldCentricSimTest {
    private static final double EPS = 1e-9;

    /** Field direction (radians) the robot translates in for these sticks, or NaN if it doesn't translate. */
    private static double fieldMotion(double lx, double ly, double pedroHeading, double away, double trim) {
        double front = FieldCentricMecanum.frontAngle(pedroHeading, away, trim);
        double[] p = FieldCentricMecanum.mix(lx, ly, 0, null, FieldCentricMecanum.mixHeading(front), 1);
        double fwd = (p[0] + p[1] + p[2] + p[3]) / 4, right = (p[0] - p[1] - p[2] + p[3]) / 4;
        double phi = pedroHeading + DRIVE_HEADING_OFFSET; // FieldC forward in the field
        double vx = fwd * Math.cos(phi) + right * Math.cos(phi - Math.PI / 2);
        double vy = fwd * Math.sin(phi) + right * Math.sin(phi - Math.PI / 2);
        return Math.hypot(vx, vy) < 1e-6 ? Double.NaN : Math.atan2(vy, vx);
    }

    private static void assertAngle(String msg, double expected, double actual) {
        assertTrue(msg + ": got NaN", Double.isFinite(actual));
        assertEquals(msg, 0, Vec.wrap(actual - expected), EPS);
    }

    @Test
    public void stickUpIsAwayAndStickRightIsDriversRight_anyHeading_bothAlliances() {
        for (boolean red : new boolean[]{false, true}) {
            double away = TeleOpConfig.awayHeading(red);
            for (int deg = -180; deg < 180; deg += 15) {
                double h = Math.toRadians(deg);
                String at = (red ? "RED" : "BLUE") + " heading " + deg;
                assertAngle(at + " stick up", away, fieldMotion(0, -1, h, away, 0));
                assertAngle(at + " stick down", away + Math.PI, fieldMotion(0, 1, h, away, 0));
                assertAngle(at + " stick right", away - Math.PI / 2, fieldMotion(1, 0, h, away, 0));
                assertAngle(at + " stick left", away + Math.PI / 2, fieldMotion(-1, 0, h, away, 0));
            }
        }
    }

    @Test
    public void redAwayIsBlueAwayRotated180() {
        assertAngle("red vs blue", TeleOpConfig.awayHeading(false) + Math.PI, TeleOpConfig.awayHeading(true));
    }

    /** From the alliance Auto start, the new field-pose drive gives the SAME motor powers as the old START reset. */
    @Test
    public void matchesOldStartResetBehaviourFromAllianceStart() {
        double[][] sticks = {{0, -1}, {1, 0}, {.5, -.5}, {-.3, .8}, {.7, .2}};
        for (boolean red : new boolean[]{false, true}) {
            double h0 = TeleOpConfig.allianceStart(red)[2], away = TeleOpConfig.awayHeading(red);
            for (int deg = -180; deg < 180; deg += 20) {
                double h = Math.toRadians(deg);
                double oldHeading = (h - h0) + DRIVE_HEADING_OFFSET; // old: resetHeading(raw.h) at START
                double newHeading = FieldCentricMecanum.mixHeading(FieldCentricMecanum.frontAngle(h, away, 0));
                for (double[] s : sticks) {
                    double[] a = FieldCentricMecanum.mix(s[0], s[1], .4, null, oldHeading, 1);
                    double[] b = FieldCentricMecanum.mix(s[0], s[1], .4, null, newHeading, 1);
                    for (int i = 0; i < 4; i++)
                        assertEquals((red ? "RED" : "BLUE") + " h=" + deg + " motor " + i, a[i], b[i], EPS);
                }
            }
        }
    }

    /** Auto handoff at any pose: stick up still goes away from the drivers (the old START reset would not). */
    @Test
    public void autoHandoffAtOddHeadingStillDrivesAway() {
        double away = TeleOpConfig.awayHeading(false);
        double handoff = Math.toRadians(123);
        assertAngle("handoff stick up", away, fieldMotion(0, -1, handoff, away, 0));
        assertAngle("handoff stick right", away - Math.PI / 2, fieldMotion(1, 0, handoff, away, 0));
    }

    /** Options trim: wherever the front points at the press becomes "away", even if BLUE_AWAY_HEADING_DEG is wrong. */
    @Test
    public void optionsTrimMakesCurrentFrontDirectionAway() {
        double wrongAway = Math.toRadians(-90 + 37);
        for (int deg = -180; deg < 180; deg += 30) {
            double pressHeading = Math.toRadians(deg);
            double trim = Vec.wrap(pressHeading - wrongAway); // what BioBuzzTeleOp stores on Options
            assertEquals("front angle right after Options", 0, FieldCentricMecanum.frontAngle(pressHeading, wrongAway, trim), EPS);
            for (int later = -180; later < 180; later += 45) {
                double h = Math.toRadians(later);
                assertAngle("press " + deg + ", now " + later + ": stick up", pressHeading, fieldMotion(0, -1, h, wrongAway, trim));
            }
        }
    }

    /** Hub-IMU fallback after syncImu(frontAngle) tracks the same angle as the Pinpoint path. */
    @Test
    public void imuFallbackMatchesPinpointPath() {
        double away = TeleOpConfig.awayHeading(true), trim = Math.toRadians(12);
        double syncHeading = Math.toRadians(70), base = FieldCentricMecanum.frontAngle(syncHeading, away, trim);
        for (int deg = -180; deg < 180; deg += 10) {
            double h = Math.toRadians(deg), imuYaw = Vec.wrap(h - syncHeading); // IMU reset at sync
            assertAngle("fallback at " + deg, FieldCentricMecanum.frontAngle(h, away, trim), Vec.wrap(imuYaw + base));
        }
    }

    /** A bad Pedro heading gives NaN, so driveField falls back to the IMU instead of driving on garbage. */
    @Test
    public void nanHeadingFallsBack() {
        assertTrue(Double.isNaN(FieldCentricMecanum.frontAngle(Double.NaN, 0, 0)));
    }

    /** Rotation is not affected by heading. */
    @Test
    public void turnStickIndependentOfHeading() {
        double[] ref = FieldCentricMecanum.mix(0, 0, .6, null, 0, 1);
        for (int deg = -180; deg < 180; deg += 30) {
            double[] p = FieldCentricMecanum.mix(0, 0, .6, null, Math.toRadians(deg), 1);
            for (int i = 0; i < 4; i++) assertEquals(ref[i], p[i], EPS);
        }
    }
}
