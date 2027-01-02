package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.geometry.se2.DirectionSE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.path.se2.PathSE2;
import org.team100.lib.path.se2.PathSE2Factory;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.pathfinding.JordanCurveMapR2;
import org.team100.lib.spline.se2.SplineSE2;
import org.team100.lib.spline.se2.SplineSE2Factory;
import org.team100.lib.state.StateSE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.team100.lib.trajectory.se2.TrajectorySE2Factory;
import org.team100.lib.trajectory.se2.constraint.ConstantConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.wpilib.math.geometry.Translation2d;

public class ThetaStarTrajectory implements Function<StateSE2, TrajectorySE2Actuation> {
    private static final boolean DEBUG = false;
    private static final int MAX_VEL = 6;
    private static final int MAX_ACC = 12;
    private static final double DEFAULT_SCALE = 1.2;
    private final Supplier<Translation2d> m_end;
    private final FieldThetaStar m_planner;
    private final PathSE2Factory m_pathFactory;
    private final TrajectorySE2Factory m_trajFactory;

    public ThetaStarTrajectory(Supplier<Translation2d> end) {
        m_end = end;
        JordanCurveMapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);
        Grid grid = new Grid(
                map,
                Grid2026.extent,
                Grid2026.SCALE);
        ThetaStar th = new ThetaStar(grid, new DDA());
        m_planner = new FieldThetaStar(th, Grid2026.SCALE);
        m_pathFactory = new PathSE2Factory();
        List<TimingConstraint> constraints = List.of(new ConstantConstraint(MAX_VEL, MAX_ACC));
        m_trajFactory = new TrajectorySE2Factory(constraints);
    }

    @Override
    public TrajectorySE2Actuation apply(StateSE2 state) {
        Translation2d start = state.translation();
        Translation2d end = m_end.get();
        List<Translation2d> path = m_planner.fieldSearch(start, end);
        if (DEBUG)
            System.out.println(path);
        List<WindingWaypointSE2> waypoints = waypoints(state, path);
        List<SplineSE2> splines = SplineSE2Factory.splinesFromWaypoints(waypoints);
        PathSE2 pathSE2 = m_pathFactory.get(splines);
        return m_trajFactory.fromPath(pathSE2, state.velocity().norm(), 0);
    }

    /** This is the Catmul-Rom procedure for directions */
    private List<WindingWaypointSE2> waypoints(StateSE2 state, List<Translation2d> path) {
        List<WindingWaypointSE2> waypoints = new ArrayList<>();
        for (int i = 0; i < path.size(); ++i) {
            Translation2d t1 = path.get(i);
            // always use start rotation
            WindingPose2d p = new WindingPose2d(t1, state.rotation().getRadians());
            DirectionSE2 course;
            double scale = DEFAULT_SCALE;
            if (i == 0) {
                if (state.velocity().norm() > 0.1) {
                    // Moving, use the current direction
                    course = state.course();
                    // Adjust scale to match speed
                    scale = 0.8 * DEFAULT_SCALE * state.velocity().norm() / MAX_VEL;
                } else {
                    // Not moving, use the first segment
                    Translation2d t2 = path.get(i + 1);
                    course = DirectionSE2.irrotational(t2.minus(t1).getAngle().get());
                }
            } else if (i == path.size() - 1) {
                // use the last segment
                Translation2d t0 = path.get(i - 1);
                course = DirectionSE2.irrotational(t1.minus(t0).getAngle().get());
            } else {
                // use the secant
                Translation2d t0 = path.get(i - 1);
                Translation2d t2 = path.get(i + 1);
                course = DirectionSE2.irrotational(t2.minus(t0).getAngle().get());
            }
            waypoints.add(new WindingWaypointSE2(p, course, scale));
        }
        return waypoints;
    }
}
