package org.team100.lib.pathfinding;

import java.util.List;

import org.team100.lib.geometry.r2.JordanCurve;
import org.wpilib.math.geometry.Translation2d;

public class JordanCurveMapR2 implements MapR2 {
    private final List<? extends JordanCurve> m_boundary;
    private final List<? extends JordanCurve> m_obstacles;

    public JordanCurveMapR2(List<? extends JordanCurve> boundary, List<? extends JordanCurve> obstacles) {
        m_boundary = boundary;
        m_obstacles = obstacles;
    }

    @Override
    public boolean blocked(Translation2d p) {
        for (JordanCurve r : m_boundary) {
            if (!r.contains(p))
                return true;
        }
        for (JordanCurve r : m_obstacles) {
            if (r.contains(p))
                return true;
        }
        return false;
    }

}
