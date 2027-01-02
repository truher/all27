package org.team100.lib.pathfinding.theta_star;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.r2.BoxR2;
import org.team100.lib.geometry.se2.DirectionSE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.path.se2.PathSE2;
import org.team100.lib.path.se2.PathSE2Factory;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.pathfinding.JordanCurveMapR2;
import org.team100.lib.pathfinding.MapR2;
import org.team100.lib.spline.se2.SplineSE2;
import org.team100.lib.spline.se2.SplineSE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2ToVectorSeries;
import org.team100.lib.trajectory.se2.constraint.ConstantConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.team100.lib.util.ChartUtil;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;

public class ThetaStarTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        MapR2 map = new MapR2() {
            Rectangle2d r = new Rectangle2d(
                    new Translation2d(0.2, 0.4),
                    new Translation2d(0.8, 0.6));

            @Override
            public boolean blocked(Translation2d p) {
                return r.contains(p);
            }
        };
        ThetaStar th = new ThetaStar(
                new Grid(
                        map,
                        new BoxR2(new Translation2d(0, 0), new Translation2d(1, 1)),
                        0.2),
                new Bresenham());
        List<Point> path = th.search(1, 1, 3, 4);
        if (DEBUG) {
            System.out.println(path);
            Draw.draw(th.grid, path);
        }
    }

    @Test
    void test1() {
        MapR2 map = new MapR2() {
            Rectangle2d r = new Rectangle2d(
                    new Translation2d(0.2, 0.4),
                    new Translation2d(0.8, 0.6));

            @Override
            public boolean blocked(Translation2d p) {
                return r.contains(p);
            }
        };
        ThetaStar th = new ThetaStar(
                new Grid(
                        map,
                        new BoxR2(new Translation2d(0, 0), new Translation2d(1, 1)),
                        0.2),
                new DDA());
        List<Point> path = th.search(1, 1, 3, 4);
        if (DEBUG) {
            System.out.println(path);
            Draw.draw(th.grid, path);
        }
    }

    @Test
    void testPerformance() {
        MapR2 map = new MapR2() {
            @Override
            public boolean blocked(Translation2d p) {
                return false;
            }
        };
        Grid grid2 = new Grid(
                map,
                new BoxR2(new Translation2d(0, 0), new Translation2d(16, 8)),
                0.2);
        assertEquals(80, grid2.cols());
        assertEquals(40, grid2.rows());
        ThetaStar th = new ThetaStar(grid2, new DDA());
        List<Point> path = new ArrayList<>();
        int N = 1000;
        long t0 = System.nanoTime();
        for (int i = 0; i < N; ++i) {
            // ET is proportional to area.
            // On my machine: 1.5 ms for 160x80, 0.4 ms for 80x40
            path = th.search(0, 0, 79, 39);
        }
        long t1 = System.nanoTime();
        if (DEBUG) {
            System.out.printf("ET (sec) %f\n", (t1 - t0) / (1e9 * N));
            System.out.println(path);
            Draw.draw(th.grid, path);
        }
    }

    @Test
    void test2026() {
        JordanCurveMapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);
        Grid grid = new Grid(
                map,
                Grid2026.extent,
                Grid2026.SCALE);
        ThetaStar th = new ThetaStar(grid, new DDA());
        FieldThetaStar fts = new FieldThetaStar(th, Grid2026.SCALE);
        List<Point> path = fts.search(new Translation2d(2, 3.5), new Translation2d(14, 4.5));
        if (DEBUG) {
            Draw.draw(grid, path);
        }
    }

    @Test
    void testPath() {
        JordanCurveMapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);
        Grid grid = new Grid(
                map,
                Grid2026.extent,
                Grid2026.SCALE);
        ThetaStar th = new ThetaStar(grid, new DDA());
        FieldThetaStar fts = new FieldThetaStar(th, Grid2026.SCALE);
        List<Translation2d> path = fts.fieldSearch(new Translation2d(2, 3.5), new Translation2d(14, 4.5));

        List<WindingWaypointSE2> waypoints = new ArrayList<>();
        for (int i = 0; i < path.size(); ++i) {
            Translation2d t1 = path.get(i);
            WindingPose2d p = new WindingPose2d(t1, 0);
            DirectionSE2 course;
            if (i == 0) {
                // use the first segment
                Translation2d t2 = path.get(i + 1);
                course = DirectionSE2.irrotational(t2.minus(t1).getAngle().get());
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

            waypoints.add(new WindingWaypointSE2(p, course, 1.2));
        }

        List<SplineSE2> splines = SplineSE2Factory.splinesFromWaypoints(waypoints);

        PathSE2Factory pathFactory = new PathSE2Factory();
        PathSE2 pathSE2 = pathFactory.get(splines);

        List<TimingConstraint> constraints = List.of(new ConstantConstraint(3, 6));
        TrajectorySE2Factory tFactory = new TrajectorySE2Factory(constraints);

        TrajectorySE2 traj = tFactory.fromPath(pathSE2, 0, 0);
        if (DEBUG) {
            System.out.println(traj);
        }
        ChartUtil.plotOverlay(new TrajectorySE2ToVectorSeries(0.1).convert(traj), 500);

    }

}
