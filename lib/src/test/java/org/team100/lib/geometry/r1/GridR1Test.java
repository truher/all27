package org.team100.lib.geometry.r1;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

public class GridR1Test {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        // the cell edges coincide with the extent.
        GridR1 g = new GridR1(BoxR1.extent(0, 1), 0.2);
        assertEquals(5, g.n());
        if (DEBUG) {
            for (double x = -0.1; x < 1.1; x += 0.01) {
                int i = g.i(x);
                double y = g.x(i);
                System.out.printf("%.2f %d %.2f\n", x, i, y);
            }
            for (int i = -1; i < 7; ++i) {
                double x = g.x(i);
                System.out.printf("%d %.2f\n", i, x);
            }
        }
        assertEquals(0, g.i(-0.20), 0.001);
        assertEquals(0, g.i(-0.10), 0.001);
        assertEquals(0, g.i(-0.05), 0.001);
        assertEquals(0, g.i(0.00), 0.001);
        assertEquals(0, g.i(0.05), 0.001);
        assertEquals(0, g.i(0.10), 0.001);
        assertEquals(0, g.i(0.15), 0.001);

        assertEquals(1, g.i(0.20), 0.001);
        assertEquals(1, g.i(0.25), 0.001);
        assertEquals(1, g.i(0.30), 0.001);
        assertEquals(1, g.i(0.35), 0.001);

        assertEquals(2, g.i(0.40), 0.001);
        assertEquals(2, g.i(0.45), 0.001);
        assertEquals(2, g.i(0.50), 0.001);
        assertEquals(2, g.i(0.55), 0.001);
        assertEquals(2, g.i(0.60), 0.001);

        assertEquals(3, g.i(0.65), 0.001);
        assertEquals(3, g.i(0.70), 0.001);
        assertEquals(3, g.i(0.75), 0.001);

        assertEquals(4, g.i(0.80), 0.001);
        assertEquals(4, g.i(0.85), 0.001);
        assertEquals(4, g.i(0.90), 0.001);
        assertEquals(4, g.i(0.95), 0.001);
        assertEquals(4, g.i(1.00), 0.001);
        assertEquals(4, g.i(1.05), 0.001);
        assertEquals(4, g.i(1.10), 0.001);
        assertEquals(4, g.i(1.20), 0.001);

        assertEquals(0.1, g.x(0), 0.001);
        assertEquals(0.3, g.x(1), 0.001);
        assertEquals(0.5, g.x(2), 0.001);
        assertEquals(0.7, g.x(3), 0.001);
        assertEquals(0.9, g.x(4), 0.001);
    }

    @Test
    void test1() {
        // the last cell extends beyond the boundary
        GridR1 g = new GridR1(BoxR1.extent(0, 0.9), 0.2);
        assertEquals(5, g.n());
    }

}
