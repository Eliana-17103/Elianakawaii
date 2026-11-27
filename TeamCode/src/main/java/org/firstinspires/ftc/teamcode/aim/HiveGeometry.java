package org.firstinspires.ftc.teamcode.aim;

/**
 * BIOBUZZ hive geometry + max-torque aim-point solver.
 *
 * Frame convention (hive-local):
 *   a = along the pivot axis
 *   u = along the arm (cell-to-cell), w = upCellSign * u = distance OUTWARD from pivot toward the up cell
 *
 * Torque model: a falling ball delivers mostly-downward impulse Jz at its landing point, so
 * torque ~ |Jz| * w_L. We therefore land as far outward (max w) as the entry geometry allows.
 * Entry feasibility: entry point E = L - k*d must lie inside the opening (shrunk by ball radius + margin),
 * where d = horizontal unit direction robot->target and k = CELL_DEPTH / tan(entry descent angle).
 */
public final class HiveGeometry {
    private HiveGeometry() {}

    public enum Alliance { RED, BLUE }

    /** Solver result. Field coordinates are Pedro inches. */
    public static final class AimPoint {
        public final double x, y;
        public final double torqueArmIn;   // w_L: lever arm of the landing point
        public final boolean feasible;     // false => entry angle too shallow here; best-effort point
        AimPoint(double x, double y, double arm, boolean ok) {
            this.x = x; this.y = y; this.torqueArmIn = arm; this.feasible = ok;
        }
    }

    // ---------- From the Competition Manual (nominal, +/-1 in) ----------
    public static final double FIELD_SIZE_IN        = 144.0;   // 9.2
    public static final double FIELD_CENTER_X       = 72.0;
    public static final double FIELD_CENTER_Y       = 72.0;
    public static final double FRAME_WIDTH_IN       = 49.46;   // 9.6.1
    public static final double PIVOT_HEIGHT_IN      = 43.95;   // 9.6.1
    public static final double CELL_SPACING_IN      = 18.8;    // 9.6.2 (cell-to-cell)
    public static final double CELL_OPEN_WIDTH_IN   = 20.0;    // along pivot axis
    public static final double CELL_OPEN_LENGTH_IN  = 14.0;    // along the arm
    public static final double CELL_DEPTH_IN        = 12.0;    // vertical drop inside cell
    public static final double POLLEN_RADIUS_IN     = 1.4;     // 2.8 in dia (9.8)
    public static final double NECTAR_RADIUS_IN     = 1.8;     // 3.6 in dia (9.8)

    // ---------- Assumptions: VERIFY against CAD / Figures 9-8 to 9-10 ----------
    /** Pivot-axis direction in Pedro coords. 0 = axis along +X (arm along Y, cells toward audience/far wall). */
    public static final double PIVOT_AXIS_ANGLE_RAD = 0.0;
    /** Manual: red alliance area is on the LEFT from the audience view. True if that is low-X in your Pedro frame. */
    public static final boolean RED_HIVE_AT_LOW_X = true;
    /** Each hive's centerline offset from field center along the pivot axis. Placeholder = frame width / 4. */
    public static final double HIVE_AXIS_OFFSET_IN = FRAME_WIDTH_IN / 4.0;
    /**
     * Ball descent angle below horizontal at the cell opening. Measure from your shooter.
     * NOTE: this is a hard constraint. Drift while falling through the 12 in depth is 12/tan(angle); the usable
     * opening length is only ~9 in after ball radius + margin, so shots along the arm need roughly >= 55 deg.
     */
    public static final double ENTRY_DESCENT_ANGLE_RAD = Math.toRadians(60.0);
    /** Extra clearance from rims beyond ball radius. */
    public static final double RIM_MARGIN_IN = 1.0;

    public static double[] hiveCenter(Alliance alliance) {
        double ax = Math.cos(PIVOT_AXIS_ANGLE_RAD), ay = Math.sin(PIVOT_AXIS_ANGLE_RAD);
        double redSign = RED_HIVE_AT_LOW_X ? -1.0 : 1.0;
        double s = (alliance == Alliance.RED ? redSign : -redSign) * HIVE_AXIS_OFFSET_IN;
        return new double[]{FIELD_CENTER_X + s * ax, FIELD_CENTER_Y + s * ay};
    }

    /** @param upCellSign +1 if the up-facing cell is on the +u side of the pivot, -1 otherwise */
    public static AimPoint solve(double rx, double ry, Alliance alliance,
                                 int upCellSign, double ballRadiusIn) {
        double[] c = hiveCenter(alliance);
        double ax = Math.cos(PIVOT_AXIS_ANGLE_RAD), ay = Math.sin(PIVOT_AXIS_ANGLE_RAD);
        double ux = -ay, uy = ax;                       // arm direction (a rotated +90 deg)
        double sgn = upCellSign >= 0 ? 1.0 : -1.0;

        double dx = rx - c[0], dy = ry - c[1];
        double ra = dx * ax + dy * ay;
        double rw = sgn * (dx * ux + dy * uy);

        double r = ballRadiusIn + RIM_MARGIN_IN;
        double halfA = CELL_OPEN_WIDTH_IN / 2.0 - r;
        double wc = CELL_SPACING_IN / 2.0;
        double wLo = wc - CELL_OPEN_LENGTH_IN / 2.0 + r;
        double wHi = wc + CELL_OPEN_LENGTH_IN / 2.0 - r;
        double k = CELL_DEPTH_IN / Math.tan(ENTRY_DESCENT_ANGLE_RAD);

        double la = 0.0, lw = wc;
        boolean feasible = true;
        for (int i = 0; i < 4; i++) {
            double va = la - ra, vw = lw - rw;
            double n = Math.hypot(va, vw);
            if (n < 1e-6) break;
            double da = va / n, dw = vw / n;

            double aLo = Math.max(-halfA, -halfA + k * da);
            double aHi = Math.min( halfA,  halfA + k * da);
            double wLoV = Math.max(wLo, wLo + k * dw);
            double wHiV = Math.min(wHi, wHi + k * dw);

            if (aLo > aHi || wLoV > wHiV) {     // entry angle too shallow for this approach direction
                feasible = false;               // best effort: center the ball's drift inside the opening
                la = (aLo > aHi) ? 0.0 : 0.5 * (aLo + aHi);
                lw = Math.max(wLo, Math.min(wHi, wc + 0.5 * k * dw));
                break;
            }
            feasible = true;
            la = 0.5 * (aLo + aHi);             // max lateral clearance
            lw = wHiV;                          // max torque arm
        }

        double x = c[0] + la * ax + sgn * lw * ux;
        double y = c[1] + la * ay + sgn * lw * uy;
        return new AimPoint(x, y, lw, feasible);
    }
}
