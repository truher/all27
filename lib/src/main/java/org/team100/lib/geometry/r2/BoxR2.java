package org.team100.lib.geometry.r2;

import java.util.List;

import org.team100.lib.geometry.r1.BoxR1;
import org.wpilib.math.geometry.Translation2d;

/** A box in R2 is a rectangle which is always aligned to the axes */
public class BoxR2 {
    private final Translation2d m_center;
    private final double m_width;
    private final double m_height;

    public BoxR2(Translation2d center, double width, double height) {
        m_center = center;
        m_width = width;
        m_height = height;
    }

    public BoxR2(Translation2d min, Translation2d max) {
        m_center = min.plus(max).div(2);
        Translation2d d = max.minus(min);
        m_width = d.getX();
        m_height = d.getY();
    }

    public Translation2d getCenter() {
        return m_center;
    }

    public double getWidth() {
        return m_width;
    }

    public double getHeight() {
        return m_height;
    }

    public Translation2d getMin() {
        return m_center.minus(new Translation2d(m_width / 2, m_height / 2));
    }

    public Translation2d getMax() {
        return m_center.plus(new Translation2d(m_width / 2, m_height / 2));
    }

    public BoxR1 xbox() {
        return BoxR1.symmetric(m_center.getX(), m_width);
    }

    public BoxR1 ybox() {
        return BoxR1.symmetric(m_center.getY(), m_height);
    }

    public List<Translation2d> getVertices() {
        return List.of(
                new Translation2d(m_center.getX() - m_width / 2, m_center.getY() - m_height / 2),
                new Translation2d(m_center.getX() + m_width / 2, m_center.getY() - m_height / 2),
                new Translation2d(m_center.getX() + m_width / 2, m_center.getY() + m_height / 2),
                new Translation2d(m_center.getX() - m_width / 2, m_center.getY() + m_height / 2));
    }

    /** True if the box (including its boundary) contains the point */
    public boolean contains(Translation2d p) {
        return p.getX() >= (m_center.getX() - m_width / 2)
                && p.getX() <= (m_center.getX() + m_width / 2)
                && p.getY() >= (m_center.getY() - m_height / 2)
                && p.getY() <= (m_center.getY() + m_height / 2);
    }

}
