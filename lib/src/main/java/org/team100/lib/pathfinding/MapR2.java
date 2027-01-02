package org.team100.lib.pathfinding;

/** Map of obstacles in two dimensions. */
public interface MapR2 {
    /** True if the point is contained by an obstacle */
    boolean blocked(double x, double y);
}