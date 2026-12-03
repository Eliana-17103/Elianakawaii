package org.firstinspires.ftc.teamcode.balltrackingv1;

import org.firstinspires.ftc.teamcode.aimv3.Vec;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Pure intake-first approach geometry (no hardware), unit-tested.
 * <p>
 * The robot always drives INTAKE first along {@code dir} (unit field vector, robot -> ball), with its heading set so
 * the intake faces {@code dir}. Balls near a wall are approached straight on (perpendicular to the wall, corners at
 * 45 deg) from a staging point with room to rotate, and every planned robot-center point is kept inside the field so
 * the 18" frame never hits a wall.
 */
public final class ApproachPlanner {
    private ApproachPlanner() {
    }

    public static final class Plan {
        /** Staging point for wall balls; NaN when the ball can be approached directly. */
        public final double stageX, stageY;
        /** Travel direction, intake leading (unit, field frame). */
        public final double dirX, dirY;
        /** Robot-center point where the intake has swallowed the ball (clamped inside the field). */
        public final double captureX, captureY;
        /** Pedro robot heading (launcher direction) that points the intake along dir. */
        public final double heading;
        /** False when wall clamping keeps the intake from reaching the ball. */
        public final boolean reachable;
        /** Path length robot -> (stage) -> capture, inches. */
        public final double cost;

        Plan(double stageX, double stageY, double dirX, double dirY, double captureX, double captureY, boolean reachable, double cost) {
            this.stageX = stageX;
            this.stageY = stageY;
            this.dirX = dirX;
            this.dirY = dirY;
            this.captureX = captureX;
            this.captureY = captureY;
            this.heading = intakeHeading(dirX, dirY);
            this.reachable = reachable;
            this.cost = cost;
        }

        public boolean staged() {
            return Double.isFinite(stageX) && Double.isFinite(stageY);
        }
    }

    public static Plan plan(double ballX, double ballY, double robotX, double robotY) {
        double nx = inward(ballX), ny = inward(ballY);
        double stageX = Double.NaN, stageY = Double.NaN, dirX, dirY;
        if (nx != 0 || ny != 0) {
            double n = Math.hypot(nx, ny);
            nx /= n;
            ny /= n;
            dirX = -nx; // drive toward the wall, intake leading
            dirY = -ny;
            double room = halfDiagonal() + WALL_CLEARANCE_IN;
            stageX = clamp(ballX + nx * STAGE_DISTANCE_IN, room);
            stageY = clamp(ballY + ny * STAGE_DISTANCE_IN, room);
        } else {
            double dx = ballX - robotX, dy = ballY - robotY, d = Math.hypot(dx, dy);
            dirX = d > 1e-6 ? dx / d : 1;
            dirY = d > 1e-6 ? dy / d : 0;
        }
        double[] capture = capture(ballX, ballY, dirX, dirY);
        boolean reachable = capture[2] <= REACH_SLOP_IN;
        double cost = Double.isFinite(stageX)
                ? Math.hypot(stageX - robotX, stageY - robotY) + Math.hypot(capture[0] - stageX, capture[1] - stageY)
                : Math.hypot(capture[0] - robotX, capture[1] - robotY);
        return new Plan(stageX, stageY, dirX, dirY, capture[0], capture[1], reachable, cost);
    }

    /**
     * Robot-center capture point for a ball approached along dir, clamped inside the field.
     *
     * @return {x, y, howFarClampingMovedIt}
     */
    public static double[] capture(double ballX, double ballY, double dirX, double dirY) {
        double back = INTAKE_REACH_IN - INTAKE_OVERDRIVE_IN;
        double ix = ballX - dirX * back, iy = ballY - dirY * back;
        double min = Math.max(ROBOT_LENGTH_IN, ROBOT_WIDTH_IN) / 2 + WALL_CLEARANCE_IN;
        double cx = clamp(ix, min), cy = clamp(iy, min);
        return new double[]{cx, cy, Math.hypot(cx - ix, cy - iy)};
    }

    /** Pedro heading (launcher) that makes the intake point along (dirX, dirY). */
    public static double intakeHeading(double dirX, double dirY) {
        return Vec.wrap(Math.atan2(dirY, dirX) - Math.toRadians(INTAKE_HEADING_OFFSET_DEG));
    }

    static double inward(double c) {
        if (c < NEAR_WALL_IN) return 1;
        if (c > FIELD_SIZE_IN - NEAR_WALL_IN) return -1;
        return 0;
    }

    static double halfDiagonal() {
        return Math.hypot(ROBOT_LENGTH_IN, ROBOT_WIDTH_IN) / 2;
    }

    static double clamp(double c, double margin) {
        return Vec.clamp(c, margin, FIELD_SIZE_IN - margin);
    }
}
