package org.team100.lib.pathfinding.theta_star;

/**
 * Raycast line-of-sight check, better and slower than Bresenham.
 * 
 * see
 * https://en.wikipedia.org/wiki/Digital_differential_analyzer_(graphics_algorithm)
 */
public class DDA implements Visible {

    @Override
    public boolean visible(Grid g, int x0, int y0, int x1, int y1) {
        // Same cell is always visible
        if (x0 == x1 && y0 == y1) {
            return true;
        }

        // Ray direction vector
        double dx = x1 - x0;
        double dy = y1 - y0;

        // Current grid cell
        int mapX = x0;
        int mapY = y0;

        // Step direction (+1 or -1)
        int stepX = (dx > 0) ? 1 : -1;
        int stepY = (dy > 0) ? 1 : -1;

        // Distance along the ray required to cross 1 full grid unit in X or Y
        double deltaDistX = (dx == 0) ? Double.POSITIVE_INFINITY : Math.abs(1.0 / dx);
        double deltaDistY = (dy == 0) ? Double.POSITIVE_INFINITY : Math.abs(1.0 / dy);

        // Initial distance from cell center (0.5, 0.5) to the first grid boundary
        double sideDistX = (dx == 0) ? Double.POSITIVE_INFINITY : 0.5 * deltaDistX;
        double sideDistY = (dy == 0) ? Double.POSITIVE_INFINITY : 0.5 * deltaDistY;

        // Traverse grid cells until reaching the target
        while (mapX != x1 || mapY != y1) {
            // Advance to the closest grid boundary
            if (sideDistX < sideDistY) {
                sideDistX += deltaDistX;
                mapX += stepX;
            } else if (sideDistY < sideDistX) {
                sideDistY += deltaDistY;
                mapY += stepY;
            } else {
                // Exact corner hit: step diagonally
                sideDistX += deltaDistX;
                sideDistY += deltaDistY;
                mapX += stepX;
                mapY += stepY;
            }

            // Stop if we reached the target cell (you can see a wall itself)
            if (mapX == x1 && mapY == y1) {
                return true;
            }
            
            if (g.blocked(mapX, mapY))
                return false;
        }

        return true;
    }
}
