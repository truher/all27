package org.team100.lib.geometry.r2;

import java.util.Comparator;
import java.util.List;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Sort vertexes in counterclockwise order, relative to the centroid.
 */
class PolygonVertexComparator implements Comparator<Translation2d> {
    private final Translation2d centroid;

    public PolygonVertexComparator(List<Translation2d> v) {
        centroid = new CentroidR2().apply(v);
    }

    @Override
    public int compare(Translation2d a, Translation2d b) {
        Translation2d relativeA = a.minus(centroid);
        Translation2d relativeB = b.minus(centroid);
        double angleA = relativeA.getAngle().orElse(Rotation2d.ZERO).getRadians();
        double angleB = relativeB.getAngle().orElse(Rotation2d.ZERO).getRadians();
        int cmp = Double.compare(angleA, angleB);
        if (cmp == 0) {
            // Tie-breaker
            return Double.compare(relativeA.getSquaredNorm(), relativeB.getSquaredNorm());
        }
        return cmp;
    }
}