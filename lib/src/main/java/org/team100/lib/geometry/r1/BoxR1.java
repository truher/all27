package org.team100.lib.geometry.r1;

/** A box in one dimension is a segment */
public class BoxR1 {
    private final double m_center;
    private final double m_length;

    public static BoxR1 symmetric(double center, double length) {
        return new BoxR1(center, length);
    }

    public static BoxR1 extent(double min, double max) {
        return new BoxR1((min + max) / 2, max - min);
    }

    public double center() {
        return m_center;
    }

    public double length() {
        return m_length;
    }

    public double getMin() {
        return m_center - m_length / 2;
    }

    public double getMax() {
        return m_center + m_length / 2;
    }

    private BoxR1(double center, double length) {
        m_center = center;
        m_length = length;
    }

}
