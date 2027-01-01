package org.team100.lib.geometry.r2;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class Polygon {
    private final List<Translation2d> m_vertices;

    public Polygon(List<Translation2d> vertices) {
        // assume vertices are unordered, sort them in CCW order
        m_vertices = sort(vertices);
    }

    public List<Translation2d> vertices() {
        return m_vertices;
    }

    /** Returns a new polygon with edges offset l from this */
    public Polygon offset(double l) {
        int n = m_vertices.size();
        List<Translation2d> result = new ArrayList<>(n);
        for (int i = 0; i < n; i++) {
            Translation2d v0 = m_vertices.get((i - 1 + n) % n);
            Translation2d v1 = m_vertices.get(i);
            Translation2d v2 = m_vertices.get((i + 1) % n);

            // Edges
            Translation2d e01 = v1.minus(v0);
            double e01norm = e01.getNorm();

            Translation2d e12 = v2.minus(v1);
            double e12norm = e12.getNorm();

            if (e01norm < 1e-9 || e12norm < 1e-9) {
                // if the points are too close together, do nothing
                result.add(new Translation2d(v1.getX(), v1.getY()));
                continue;
            }

            // Unit normals
            Translation2d n1 = new Translation2d(e01.getY(), -e01.getX()).div(e01norm);
            Translation2d n2 = new Translation2d(e12.getY(), -e12.getX()).div(e12norm);

            // Vertex bisector
            Translation2d sum = n1.plus(n2);
            double bLen = sum.getNorm();

            if (bLen < 1e-9) {
                // The angle is very sharp, so split the vertex
                result.add(v1.plus(n1).times(l));
                result.add(v1.plus(n2).times(l));
            } else {
                Translation2d bisector = sum.div(bLen);
                double dot = n1.dot(bisector); // this is the cosine
                double offsetLength = l / Math.max(dot, 0.1);
                result.add(v1.plus(bisector.times(offsetLength)));
            }
        }
        return new Polygon(result);
    }

    /**
     * The "Shoelace Formula"
     * 
     * https://en.wikipedia.org/wiki/Shoelace_formula
     */
    static double signedArea(List<Translation2d> vertices) {
        int n = vertices.size();
        double signedArea = 0.0;
        for (int i = 0; i < n; i++) {
            Translation2d p1 = vertices.get(i);
            Translation2d p2 = vertices.get((i + 1) % n);
            signedArea += (p1.getX() * p2.getY()) - (p2.getX() * p1.getY());
        }
        return signedArea / 2;
    }

    /**
     * Returns the vertices sorted in counterclockwise order.
     */
    static List<Translation2d> sort(List<Translation2d> v) {
        Translation2d centroid = new CentroidR2().apply(v);
        List<Translation2d> sorted = new ArrayList<>(v);
        sorted.sort((a, b) -> {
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
        });
        return sorted;
    }
}
