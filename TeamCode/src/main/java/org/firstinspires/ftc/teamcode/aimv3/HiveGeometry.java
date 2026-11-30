package org.firstinspires.ftc.teamcode.aimv3;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
/** Rounded pentagonal opening: conservative chord polygon from the STEP front rib inner wire.
 * Local a: pivot-axis direction; b: outward/down along opening; n: outward/up.
 * Depth model uses an eroded straight prism, not a contact/bounce simulation.
 */
public final class HiveGeometry {
    // CCW inner-rim chords, centered at polygon centroid. Rounded corners are inscribed, not circumscribed.
    private static final double[][] RIM = {
            {
                    -.5531, -8.1998
            },
            {
                    .5531,
                    -8.1998
            },
            {
                    9.5531,
                    -2.4498
            },
            {
                    9.6807,
                    -2.3535
            },
            {
                    10.0148,
                    -1.7436
            },
            {
                    10.0273,
                    -1.5842
            },
            {
                    10.0273,
                    4.6658
            },
            {
                    9,
                    5.6931
            },
            {
                    -9,
                    5.6931
            },
            {
                    -10.0273,
                    4.6658
            },
            {
                    -10.0273,
                    -1.5842
            },
            {
                    -10.0148,
                    -1.7436
            },
            {
                    -9.6807,
                    -2.3535
            },
            {
                    -9.5531,
                    -2.4498
            }
    };
    public static final class Cell {
        public final int sign;
        public final Vec center, axis, outward, tangent, normal;
        public Cell(int sign, Vec center) {
            this.sign = sign;
            this.center = center;
            axis = new Vec(Math.cos(PIVOT_AXIS_RAD), Math.sin(PIVOT_AXIS_RAD), 0);
            outward = new Vec(-axis.y * sign, axis.x * sign, 0);
            double a = Math.toRadians(OPENING_PLANE_DEG);
            tangent = outward.mul(Math.cos(a)).add(new Vec(0, 0, -Math.sin(a)));
            normal = outward.mul(Math.sin(a)).add(new Vec(0, 0, Math.cos(a)));
        }
        public Vec point(double a, double b) {
            return center.add(axis.mul(a)).add(tangent.mul(b));
        }
    }
    public static int cellSign(boolean audience) {
        return audience == AUDIENCE_POSITIVE_ARM ? 1 : -1;
    }
    /** CAD starting state: red audience cell up, blue scoring cell up. Driver must still confirm. */
    public static int startingSign() {
        if (startCell() == StartCell.AUDIENCE) return cellSign(true);
        if (startCell() == StartCell.SCORING) return cellSign(false);
        return cellSign(alliance() == Alliance.RED);
    }
    public static Cell nominal(int sign) {
        Vec axis = new Vec(Math.cos(PIVOT_AXIS_RAD), Math.sin(PIVOT_AXIS_RAD), 0);
        int side = (alliance() == Alliance.RED) == RED_LOW_AXIS ? -1 : 1;
        return new Cell(sign, new Vec(72, 72, OPENING_Z).add(axis.mul(side * HIVE_AXIS_OFFSET + HIVE_CENTER_SHIFT))
                .add(new Vec(-axis.y, axis.x, 0).mul(sign * OPENING_OUTWARD)));
    }
    /** Signed clearance to all inscribed polygon edges, in inches. */
    public static double clearance(double a, double b) {
        if (!Double.isFinite(a) || !Double.isFinite(b)) return Double.NEGATIVE_INFINITY;
        double min = Double.POSITIVE_INFINITY;
        for (int i = 0; i < RIM.length; i++) {
            double[] p = RIM[i], q = RIM[(i + 1) % RIM.length];
            double dx = q[0] - p[0], dy = q[1] - p[1];
            min = Math.min(min, (-dy * (a - p[0]) + dx * (b - p[1])) / Math.hypot(dx, dy));
        }
        return min;
    }
    public static boolean passage(Cell c, Vec entry, Vec velocity, double radius) {
        return passage(c, entry, velocity, radius, depth());
    }
    static boolean passage(Cell c, Vec entry, Vec velocity, double radius, boolean depth) {
        if (!entry.finite() || !velocity.finite() || !Double.isFinite(radius) || radius <= 0 || velocity.z >= 0 || velocity.dot(c.normal) >= -1) return false;
        Vec r = entry.sub(c.center);
        double pad = radius + MARGIN;
        if (Math.abs(r.dot(c.normal)) > .05 || clearance(r.dot(c.axis), r.dot(c.tangent)) < pad) return false;
        if (!depth) return true;
        // Sphere first contacts the back skin when its center is radius away. Verify the full
        // center trajectory from front-plane crossing until back contact against every side plane.
        // This intentionally rejects wall-first/bouncing shots rather than predicting their outcomes.
        double t = depthTime(c, velocity, radius);
        if (!Double.isFinite(t) || t <= 0) return false;
        double a = r.dot(c.axis), b = r.dot(c.tangent), va = velocity.dot(c.axis), vb = velocity.dot(c.tangent);
        double aa = -ShotSolver.G * c.axis.z, ab = -ShotSolver.G * c.tangent.z;
        for (int i = 0; i < RIM.length; i++) {
            double[] p = RIM[i], q = RIM[(i + 1) % RIM.length];
            double dx = q[0] - p[0], dy = q[1] - p[1], l = Math.hypot(dx, dy);
            double nx = -dy / l, ny = dx / l;
            if (minimum(nx * (a - p[0]) + ny * (b - p[1]), nx * va + ny * vb, nx * aa + ny * ab, t) < pad) return false;
        }
        return true;
    }
    static double depthTime(Cell c, Vec velocity, double radius) {
        double d = DEPTH - radius, vn = velocity.dot(c.normal), an = -ShotSolver.G * c.normal.z;
        double disc = vn * vn - 2 * an * d;
        return d <= 0 || vn >= 0 || disc < 0 ? Double.NaN : 2 * d / (-vn + Math.sqrt(disc));
    }
    /** Angular impulse per unit mass assuming ball stops at back skin. Not a tipping probability. */
    public static double impactProxy(Cell c, Vec entry, Vec velocity, double radius) {
        double t = (depth()) ? depthTime(c, velocity, radius) : 0;
        Vec g = new Vec(0, 0, -ShotSolver.G);
        Vec impact = entry.add(velocity.mul(t)).add(g.mul(.5 * t * t)).sub(c.normal.mul(t > 0 ? radius : 0));
        Vec v = velocity.add(g.mul(t));
        double outward = impact.sub(c.center).dot(c.outward) + OPENING_OUTWARD;
        double height = impact.z - PIVOT_HEIGHT;
        return -outward * v.z + height * v.dot(c.outward);
    }
    static double minimum(double p, double v, double a, double t) {
        double min = Math.min(p, p + v * t + .5 * a * t * t);
        if (a > 0) {
            double q = -v / a;
            if (q > 0 && q < t) min = Math.min(min, p + v * q + .5 * a * q * q);
        }
        return min;
    }
}