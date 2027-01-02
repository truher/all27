package org.team100.lib.pathfinding;

import org.wpilib.math.geometry.Translation2d;

/** Map of obstacles in two dimensions. */
public interface MapR2 {
    /** True if the point is contained by an obstacle */
    boolean blocked(Translation2d p);
}