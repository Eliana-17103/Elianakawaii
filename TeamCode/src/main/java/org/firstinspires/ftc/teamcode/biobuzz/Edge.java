package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * Rising-edge detector: true once per press. Use one instance per physical button.
 */
public final class Edge {
    private boolean was;

    public boolean pressed(boolean down) {
        boolean p = down && !was;
        was = down;
        return p;
    }
}
