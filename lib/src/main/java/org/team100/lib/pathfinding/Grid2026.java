package org.team100.lib.pathfinding;

import java.util.List;

import org.team100.lib.geometry.GeometryUtil;
import org.team100.lib.geometry.r2.BoxR2;
import org.wpilib.math.geometry.Translation2d;

/**
 * Grid with fixed obstacles in 2026, with 0.2 m grid and 0.4 m buffer.
 * All "open" cells have the same cost, i.e. "bump" and "trench" are the same.
 * TODO: add bump cost.
 * Depot is unmodeled.
 */
public class Grid2026 implements MapR2 {

    /**
     * Size of a grid cell, this needs to match the smallest feature you care about.
     */
    public static final double SCALE = 0.2;
    /**
     * Half the size of the robot. Obstacles grow by this much, so we can test
     * occupancy using the robot center point, instead of intersecting two polygons.
     */
    private static final double BUFFER = 0.4;
    // Actual sizes measured from Onshape.
    private static final BoxR2 field = new BoxR2(
            new Translation2d(0, 0), new Translation2d(16.5, 8.1));
    private static final BoxR2 hub1 = new BoxR2(
            new Translation2d(4.0, 3.4), new Translation2d(5.2, 4.6));
    private static final BoxR2 hub2 = new BoxR2(
            new Translation2d(12.5, 3.4), new Translation2d(11.3, 4.6));
    private static final BoxR2 trench1 = new BoxR2(
            new Translation2d(4.0, 1.3), new Translation2d(5.2, 1.6));
    private static final BoxR2 trench2 = new BoxR2(
            new Translation2d(11.3, 1.3), new Translation2d(12.5, 1.6));
    private static final BoxR2 trench3 = new BoxR2(
            new Translation2d(4.0, 6.5), new Translation2d(5.2, 6.8));
    private static final BoxR2 trench4 = new BoxR2(
            new Translation2d(11.3, 6.5), new Translation2d(12.5, 6.8));
    private static final BoxR2 tower1 = new BoxR2(
            new Translation2d(1.0, 3.3), new Translation2d(1.1, 3.3));
    private static final BoxR2 tower2 = new BoxR2(
            new Translation2d(15.4, 3.9), new Translation2d(15.5, 3.9));
    private static final BoxR2 tower3 = new BoxR2(
            new Translation2d(1.0, 4.1), new Translation2d(1.1, 4.1));
    private static final BoxR2 tower4 = new BoxR2(
            new Translation2d(15.4, 4.7), new Translation2d(15.5, 4.7));

    // point is blocked if it is not contained
    private final List<BoxR2> m_boundary;
    // point is blocked if it is contained
    private final List<BoxR2> m_obstacles;

    public Grid2026() {
        m_boundary = List.of(
                GeometryUtil.offset(field, -1.0 * BUFFER));
        m_obstacles = List.of(
                GeometryUtil.offset(hub1, BUFFER),
                GeometryUtil.offset(hub2, BUFFER),
                GeometryUtil.offset(trench1, BUFFER),
                GeometryUtil.offset(trench2, BUFFER),
                GeometryUtil.offset(trench3, BUFFER),
                GeometryUtil.offset(trench4, BUFFER),
                GeometryUtil.offset(tower1, BUFFER),
                GeometryUtil.offset(tower2, BUFFER),
                GeometryUtil.offset(tower3, BUFFER),
                GeometryUtil.offset(tower4, BUFFER));
    }

    public BoxR2 extent() {
        return new BoxR2(new Translation2d(0, 0), new Translation2d(16.5, 8.1));
    }

    @Override
    public boolean blocked(double x, double y) {
        Translation2d p = new Translation2d(x, y);
        for (BoxR2 r : m_boundary) {
            if (!r.contains(p))
                return true;
        }
        for (BoxR2 r : m_obstacles) {
            if (r.contains(p))
                return true;
        }
        return false;
    }
}
