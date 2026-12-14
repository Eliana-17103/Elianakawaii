package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Rounded pentagonal opening: conservative chord polygon from the STEP front rib inner wire.
 * Local a: pivot-axis direction; b: outward/down along opening; n: outward/up.
 * Depth model uses an eroded straight prism, not a contact/bounce simulation.
 */
public final class HiveGeometry {
    // CCW inner-rim chords, centered at polygon centroid. Rounded corners are inscribed, not circumscribed.
    private static final double[][] RIM = {
            {-.5531, -8.1998}, {.5531, -8.1998}, {9.5531, -2.4498}, {9.6807, -2.3535},
            {10.0148, -1.7436}, {10.0273, -1.5842}, {10.0273, 4.6658}, {9, 5.6931},
            {-9, 5.6931}, {-10.0273, 4.6658}, {-10.0273, -1.5842}, {-10.0148, -1.7436},
            {-9.6807, -2.3535}, {-9.5531, -2.4498}};

    public static final class Cell {
        public final int sign;
        public final Vec center, axis, outward, tangent, normal;

        public Cell(int sign, Vec center) {
            this.sign = sign;
            this.center = center;
            axis = new Vec(Math.cos(PIVOT_AXIS_RAD), Math.sin(PIVOT_AXIS_RAD), 0);
            outward = new Vec(-axis.y * sign, axis.x * sign, 0);
            double planeAngleRad = Math.toRadians(OPENING_PLANE_DEG);
            tangent = outward.mul(Math.cos(planeAngleRad)).add(new Vec(0, 0, -Math.sin(planeAngleRad)));
            normal = outward.mul(Math.sin(planeAngleRad)).add(new Vec(0, 0, Math.cos(planeAngleRad)));
        }

        public Vec point(double axisOffset, double tangentOffset) {
            return center.add(axis.mul(axisOffset)).add(tangent.mul(tangentOffset));
        }
    }

    public static int cellSign(boolean audience) {
        return audience == AUDIENCE_POSITIVE_ARM ? 1 : -1;
    }

    /**
     * CAD starting state: red audience cell up, blue scoring cell up. Driver must still confirm.
     */
    public static int startingSign() {
        if (startCell() == StartCell.AUDIENCE) return cellSign(true);
        if (startCell() == StartCell.SCORING) return cellSign(false);
        return cellSign(alliance() == Alliance.RED);
    }

    /**
     * Alliance cell center. With hiveMirrored() (mirrored Autos) the center is reflected about x = 72, which lands on
     * the other half's cell on the same (audience/scoring) side. The cell's axis/outward vectors need no change:
     * PIVOT_AXIS_RAD = 0 so outward is +-y (unchanged by an x reflection) and the rim polygon is symmetric in a.
     */
    public static Cell nominal(int sign) {
        Vec axis = new Vec(Math.cos(PIVOT_AXIS_RAD), Math.sin(PIVOT_AXIS_RAD), 0);
        int side = (alliance() == Alliance.RED) == RED_LOW_AXIS ? -1 : 1;
        Vec center = new Vec(72, 72, OPENING_Z).add(axis.mul(side * HIVE_AXIS_OFFSET + HIVE_CENTER_SHIFT))
                .add(new Vec(-axis.y, axis.x, 0).mul(sign * OPENING_OUTWARD));
        if (hiveMirrored()) center = new Vec(144 - center.x, center.y, center.z);
        return new Cell(sign, center);
    }

    /**
     * Signed clearance to all inscribed polygon edges, in inches.
     */
    public static double clearance(double axisOffset, double tangentOffset) {
        if (!Double.isFinite(axisOffset) || !Double.isFinite(tangentOffset)) return Double.NEGATIVE_INFINITY;
        double minClearance = Double.POSITIVE_INFINITY;
        for (int i = 0; i < RIM.length; i++) {
            double[] pointP = RIM[i], pointQ = RIM[(i + 1) % RIM.length];
            double dx = pointQ[0] - pointP[0], dy = pointQ[1] - pointP[1];
            minClearance = Math.min(minClearance, (-dy * (axisOffset - pointP[0]) + dx * (tangentOffset - pointP[1])) / Math.hypot(dx, dy));
        }
        return minClearance;
    }

    /**
     * Like clearance(), but as seen by a ball arriving at a horizontal angle: cos/sin of the angle between the shot
     * line and the opening's outward direction (in the horizontal plane). An edge running across the shot (the side
     * rims) is foreshortened by cos; an edge along it (top/bottom rims) is not. Ball descent is ignored (conservative).
     */
    public static double obliqueClearance(double axisOffset, double tangentOffset, double cos, double sin) {
        if (!Double.isFinite(axisOffset) || !Double.isFinite(tangentOffset) || !(cos > 0)) return Double.NEGATIVE_INFINITY;
        double minClearance = Double.POSITIVE_INFINITY;
        for (int i = 0; i < RIM.length; i++) {
            double[] pointP = RIM[i], pointQ = RIM[(i + 1) % RIM.length];
            double dx = pointQ[0] - pointP[0], dy = pointQ[1] - pointP[1], length = Math.hypot(dx, dy);
            double inPlane = (-dy * (axisOffset - pointP[0]) + dx * (tangentOffset - pointP[1])) / length;
            minClearance = Math.min(minClearance, inPlane * cos / Math.hypot(cos, dy / length * sin));
        }
        return minClearance;
    }

    public static boolean passage(Cell cell, Vec entry, Vec velocity, double radius) {
        return passage(cell, entry, velocity, radius, depth());
    }

    static boolean passage(Cell cell, Vec entry, Vec velocity, double radius, boolean enableDepth) {
        if (!entry.finite() || !velocity.finite() || !Double.isFinite(radius) || radius <= 0 || velocity.z >= 0 || velocity.dot(cell.normal) >= -1)
            return false;
        Vec relPos = entry.sub(cell.center);
        double padding = radius + MARGIN;
        if (Math.abs(relPos.dot(cell.normal)) > .05 || clearance(relPos.dot(cell.axis), relPos.dot(cell.tangent)) < padding)
            return false;
        if (!enableDepth) return true;
        // Sphere first contacts the back skin when its center is radius away. Verify the full
        // center trajectory from front-plane crossing until back contact against every side plane.
        // This intentionally rejects wall-first/bouncing shots rather than predicting their outcomes.
        double timeToDepth = depthTime(cell, velocity, radius);
        if (!Double.isFinite(timeToDepth) || timeToDepth <= 0) return false;
        double axisPos = relPos.dot(cell.axis), tangentPos = relPos.dot(cell.tangent), axisVel = velocity.dot(cell.axis), tangentVel = velocity.dot(cell.tangent);
        double axisAccel = -ShotSolver.G * cell.axis.z, tangentAccel = -ShotSolver.G * cell.tangent.z;
        for (int i = 0; i < RIM.length; i++) {
            double[] pointP = RIM[i], pointQ = RIM[(i + 1) % RIM.length];
            double dx = pointQ[0] - pointP[0], dy = pointQ[1] - pointP[1], length = Math.hypot(dx, dy);
            double normalX = -dy / length, normalY = dx / length;
            if (minimum(normalX * (axisPos - pointP[0]) + normalY * (tangentPos - pointP[1]), normalX * axisVel + normalY * tangentVel, normalX * axisAccel + normalY * tangentAccel, timeToDepth) < padding)
                return false;
        }
        return true;
    }

    static double depthTime(Cell cell, Vec velocity, double radius) {
        double netDepth = DEPTH - radius, normalVel = velocity.dot(cell.normal), normalAccel = -ShotSolver.G * cell.normal.z;
        double discriminant = normalVel * normalVel - 2 * normalAccel * netDepth;
        return netDepth <= 0 || normalVel >= 0 || discriminant < 0 ? Double.NaN : 2 * netDepth / (-normalVel + Math.sqrt(discriminant));
    }

    /**
     * Angular impulse per unit mass assuming ball stops at back skin. Not a tipping probability.
     */
    public static double impactProxy(Cell cell, Vec entry, Vec velocity, double radius) {
        double flightTime = (depth()) ? depthTime(cell, velocity, radius) : 0;
        Vec gravityVec = new Vec(0, 0, -ShotSolver.G);
        Vec impactPoint = entry.add(velocity.mul(flightTime)).add(gravityVec.mul(.5 * flightTime * flightTime)).sub(cell.normal.mul(flightTime > 0 ? radius : 0));
        Vec impactVel = velocity.add(gravityVec.mul(flightTime));
        double outwardDist = impactPoint.sub(cell.center).dot(cell.outward) + OPENING_OUTWARD;
        double heightFromPivot = impactPoint.z - PIVOT_HEIGHT;
        return -outwardDist * impactVel.z + heightFromPivot * impactVel.dot(cell.outward);
    }

    static double minimum(double pos, double vel, double accel, double duration) {
        double minVal = Math.min(pos, pos + vel * duration + .5 * accel * duration * duration);
        if (accel > 0) {
            double extremumTime = -vel / accel;
            if (extremumTime > 0 && extremumTime < duration) minVal = Math.min(minVal, pos + vel * extremumTime + .5 * accel * extremumTime * extremumTime);
        }
        return minVal;
    }
}
