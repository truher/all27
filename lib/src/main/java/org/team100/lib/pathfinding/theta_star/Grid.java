package org.team100.lib.pathfinding.theta_star;

import org.team100.lib.geometry.r1.GridR1;
import org.team100.lib.geometry.r2.BoxR2;
import org.team100.lib.pathfinding.MapR2;
import org.wpilib.math.geometry.Translation2d;

public class Grid {
    private static final boolean DEBUG = false;
    private final boolean[][] blocked;
    private final GridR1 xGrid;
    private final GridR1 yGrid;

    /**
     * Discretize the given map within the given extent, with grid spacing h.
     */
    public Grid(MapR2 map, BoxR2 extent, double h) {
        xGrid = new GridR1(extent.xbox(), h);
        yGrid = new GridR1(extent.ybox(), h);
        int cols = xGrid.n();
        int rows = yGrid.n();
        blocked = new boolean[rows][cols];

        for (int col = 0; col < cols; ++col) {
            for (int row = 0; row < rows; ++row) {
                double x = x(col);
                double y = y(row);
                boolean b = map.blocked(new Translation2d(x, y));
                if (DEBUG)
                    System.out.printf("%.1f %.1f %d %d %b\n", x, y, col, row, b);
                blocked[row][col] = b;
            }
        }

    }

    /** True if the cell is empty */
    public boolean blocked(int col, int row) {
        return col < 0 || col >= cols() || row < 0 || row >= rows() || blocked[row][col];
    }

    public boolean blockedR2(Translation2d t) {
        int col = col(t);
        int row = row(t);
        if (DEBUG)
            System.out.printf("%d %d\n", col, row);
        return blocked(col, row);
    }

    public int cols() {
        return xGrid.n();
    }

    public int rows() {
        return yGrid.n();
    }

    private int col(Translation2d t) {
        return xGrid.i(t.getX());
    }

    private int row(Translation2d t) {
        return yGrid.i(t.getY());
    }

    private double x(int col) {
        return xGrid.x(col);
    }

    private double y(int row) {
        return yGrid.x(row);
    }

}
