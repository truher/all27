package org.team100.lib.geometry.r2;

import org.wpilib.math.geometry.Translation2d;

/**
 * Any closed planar curve has an inside and an outside.
 * 
 * See https://en.wikipedia.org/wiki/Jordan_curve_theorem
 */
public interface JordanCurve {
    /**
     * True if the curve (including its boundary) contains the point.
     */
    boolean contains(Translation2d p);
}
