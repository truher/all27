package org.team100.lib.geometry.r1;

/**
 * Discretization in one dimension.
 * Cell boundaries align to extent, so the cell centers are not on the edge of
 * the extent.
 */
public class GridR1 {
    private final BoxR1 extent;
    private final double h;
    private final int n;

    public GridR1(BoxR1 extent, double h) {
        this.h = h;
        this.extent = extent;
        n = (int) Math.ceil(extent.length() / h);
    }

    public int i(double x) {
        int i = (int) ((x - extent.getMin()) / h);
        // limit to a valid bin
        return Math.clamp(i, 0, n-1);
    }

    public double x(int i) {
        double x = extent.getMin() + (i + 0.5) * h;
        return Math.clamp(x, extent.getMin() + 0.5 * h, extent.getMin() + (n - 0.5) * h);
    }

    public int n() {
        return n;
    }
}
