package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.List;

/**
 * Draw an ASCII grid with obstacles and path.
 */
public class Draw {

    /**
     * Show the open space as shaded.
     * Show the obstacles as solid.
     * Use Bresenham to draw a line between each point on the path.
     */
    public static void draw(Grid g, List<Point> path) {
        char[][] output = new char[g.rows()][g.cols()];
        for (int row = 0; row < g.rows(); ++row) {
            for (int col = 0; col < g.cols(); ++col) {
                // see https://www.compart.com/en/unicode/block/U+2580
                if (g.blocked(col, row)) {
                    output[row][col] = '\u2588'; // solid block
                } else {
                    output[row][col] = '\u2591'; // light shaded block
                }
            }
        }
        for (int i = 0; i < path.size() - 1; ++i) {
            Point p0 = path.get(i);
            Point p1 = path.get(i + 1);
            List<Point> dots = dots(p0.x, p0.y, p1.x, p1.y);
            for (Point d : dots) {
                output[d.y][d.x] = '\u2573'; // x shape
            }
        }
        System.out.println();
        // walk backwards in rows so that y is positive up
        for (int row = g.rows() - 1; row >= 0; --row) {
            for (int col = 0; col < g.cols(); ++col) {
                System.out.print(output[row][col]);
            }
            System.out.println();
        }

    }

    public static List<Point> dots(int x0, int y0, int x1, int y1) {
        List<Point> path = new ArrayList<>();
        int dx = Math.abs(x1 - x0);
        int dy = Math.abs(y1 - y0);
        int sx = x0 < x1 ? 1 : -1;
        int sy = y0 < y1 ? 1 : -1;
        int err = dx - dy;

        while (true) {
            path.add(new Point(x0, y0));
            if (x0 == x1 && y0 == y1) {
                break;
            }
            int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                x0 += sx;
            }
            if (e2 < dx) {
                err += dx;
                y0 += sy;
            }
        }
        return path;
    }

}
