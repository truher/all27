package org.team100.lib.geometry.r2;

import java.util.ArrayList;
import java.util.List;

import org.team100.lib.geometry.GeometryUtil;
import org.wpilib.math.geometry.Translation2d;

public class ConvexPolygon {
    private final List<Translation2d> m_vertices;

    public ConvexPolygon(List<Translation2d> vertices) {
        m_vertices = new ArrayList<>(vertices);
        m_vertices.sort(new PolygonVertexComparator(vertices));
        if (!isConvex(m_vertices))
            throw new IllegalArgumentException();
    }

    public ConvexPolygon(BoxR2 r) {
        this(r.getVertices());
    }

    /**
     * True if the polygon (including its boundary) contains the point.
     */
    public boolean contains(Translation2d p) {
        // A point is inside a CCW-sorted convex polygon if it is to the left of every
        // segment.
        int n = m_vertices.size();
        for (int i = 0; i < n; i++) {
            Translation2d v0 = m_vertices.get(i);
            Translation2d v1 = m_vertices.get((i + 1) % n);
            Translation2d e01 = v1.minus(v0);
            Translation2d e12 = p.minus(v1);
            if (e01.cross(e12) < 0)
                return false;
        }
        return true;
    }

    public int size() {
        return m_vertices.size();
    }

    public Translation2d get(int i) {
        return m_vertices.get(i);
    }

    public List<Translation2d> vertices() {
        return List.copyOf(m_vertices);
    }

    /**
     * Returns a new polygon with edges offset from this one.
     * 
     * Does not check for nonsensical offset values.
     */
    public ConvexPolygon offset(double offset) {
        int n = m_vertices.size();
        List<Translation2d> result = new ArrayList<>(n);
        for (int i = 0; i < n; i++) {
            // Previous, current, and next vertices
            Translation2d v0 = m_vertices.get((i - 1 + n) % n);
            Translation2d v1 = m_vertices.get(i);
            Translation2d v2 = m_vertices.get((i + 1) % n);
            // Previous and next edges
            Translation2d e01 = v1.minus(v0);
            Translation2d e12 = v2.minus(v1);
            // Previous and next unit normals, pointing out
            Translation2d n01 = GeometryUtil.unitNormal(e01);
            Translation2d n12 = GeometryUtil.unitNormal(e12);
            // Vertex unit bisector, pointing out
            Translation2d bisector = GeometryUtil.normalize(n01.plus(n12));
            // Push each edge out and also push the corner out along the
            // bisector, i.e. a 3-point approximation to a circle.
            result.add(v1.plus(n01.times(offset)));
            result.add(v1.plus(bisector.times(offset)));
            result.add(v1.plus(n12.times(offset)));
        }
        return new ConvexPolygon(result);
    }

    /**
     * The "Shoelace Formula" for polygon area.
     * 
     * https://en.wikipedia.org/wiki/Shoelace_formula
     */
    static double signedArea(List<Translation2d> vertices) {
        int n = vertices.size();
        double a = 0.0;
        for (int i = 0; i < n; i++) {
            Translation2d v0 = vertices.get(i);
            Translation2d v1 = vertices.get((i + 1) % n);
            a += v0.cross(v1);
        }
        return a / 2;
    }

    /**
     * True if every vertex in CCW order is a left turn.
     */
    static boolean isConvex(List<Translation2d> sortedVertices) {
        int n = sortedVertices.size();
        for (int i = 0; i < n; i++) {
            Translation2d v0 = sortedVertices.get((i - 1 + n) % n);
            Translation2d v1 = sortedVertices.get(i);
            Translation2d v2 = sortedVertices.get((i + 1) % n);
            Translation2d e01 = v1.minus(v0);
            Translation2d e12 = v2.minus(v1);
            if (e01.cross(e12) < 0)
                return false;
        }
        return true;
    }
}
