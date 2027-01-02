package org.team100.lib.pathfinding.hybrid_a_star;

import org.wpilib.math.geometry.Translation2d;

public class State {
    public final double t, x, y, vx, vy;

    public State(double t, double x, double y, double vx, double vy) {
        this.t = t;
        this.x = x;
        this.y = y;
        this.vx = vx;
        this.vy = vy;
    }

    public Translation2d translation() {
        return new Translation2d(x, y);
    }

    @Override
    public String toString() {
        return String.format("State [%.2f, %.2f, %.2f]",
                t, x, y);
    }
}