package org.team100.lib.pathfinding.theta_star;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.r2.BoxR2;
import org.team100.lib.pathfinding.MapR2;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;

public class GridTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        MapR2 map = new MapR2() {
            Rectangle2d r = new Rectangle2d(
                    new Translation2d(0.4, 0.2),
                    new Translation2d(0.6, 0.8));

            @Override
            public boolean blocked(double x, double y) {
                return r.contains(new Translation2d(x, y));
            }
        };
        BoxR2 extent = new BoxR2(new Translation2d(0, 0), new Translation2d(1, 1));
        double h = 0.2;
        Grid g = new Grid(map, extent, h);
        // extent is [0,1], h is 0.2, so there should be 5 cells per side.
        assertEquals(5, g.cols());
        assertEquals(5, g.rows());
        if (DEBUG)
            Draw.draw(g, List.of());
        // these should match the map above
        assertFalse(g.blockedR2(new Translation2d(0.5, 0.0)));
        assertFalse(g.blockedR2(new Translation2d(0.5, 0.1)));

        assertTrue(g.blockedR2(new Translation2d(0.5, 0.2)));
        assertTrue(g.blockedR2(new Translation2d(0.5, 0.3)));
        assertTrue(g.blockedR2(new Translation2d(0.5, 0.4)));
        assertTrue(g.blockedR2(new Translation2d(0.5, 0.5)));
        assertTrue(g.blockedR2(new Translation2d(0.5, 0.6)));
        assertTrue(g.blockedR2(new Translation2d(0.5, 0.7)));

        assertFalse(g.blockedR2(new Translation2d(0.5, 0.8)));
        assertFalse(g.blockedR2(new Translation2d(0.5, 0.9)));
        assertFalse(g.blockedR2(new Translation2d(0.5, 1.0)));
    }

}
