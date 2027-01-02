package org.team100.lib.pathfinding.hybrid_a_star;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.pathfinding.JordanCurveMapR2;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.ControlR2;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateSE2;
import org.team100.lib.trajectory.se2.ControlSE2Series;
import org.team100.lib.trajectory.se2.TimedControlSE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.wpilib.math.geometry.Translation2d;

public class HybridAStarTrajectory
        implements Function<StateSE2, TrajectorySE2Actuation> {

    private final Supplier<Translation2d> m_end;
    private final HybridAStar m_planner;

    public HybridAStarTrajectory(Supplier<Translation2d> end) {
        m_end = end;
        JordanCurveMapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);
        m_planner = new HybridAStar(map);
    }

    @Override
    public TrajectorySE2Actuation apply(StateSE2 state) {
        Translation2d p = state.translation();
        VelocitySE2 v = state.velocity();
        Translation2d end = m_end.get();
        State s0 = new State(0, p.getX(), p.getY(), v.x(), v.y());
        State s1 = new State(0, end.getX(), end.getY(), 0, 0);
        List<TimedControlR2> controls = m_planner.findPath(s0, s1);
        List<TimedControlSE2> se2List = toSe2(controls);
        return new ControlSE2Series(se2List);
    }

    /** Project R2 control into SE2 by leaving theta alone */
    private List<TimedControlSE2> toSe2(List<TimedControlR2> controls) {
        List<TimedControlSE2> se2List = new ArrayList<>();
        ControlR1 theta = new ControlR1();
        for (TimedControlR2 tc : controls) {
            ControlR2 cr2 = tc.control();
            ControlSE2 cse2 = new ControlSE2(cr2.x(), cr2.y(), theta);
            se2List.add(new TimedControlSE2(tc.time(), cse2));
        }
        return se2List;
    }
}
