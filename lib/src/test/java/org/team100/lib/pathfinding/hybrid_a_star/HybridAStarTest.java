package org.team100.lib.pathfinding.hybrid_a_star;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.pathfinding.JordanCurveMapR2;
import org.team100.lib.pathfinding.MapR2;

public class HybridAStarTest {
    @Test
    void test0() {

        State start = new State(0, 0.0, 0.0, 0.0, 0.0); // Moving right at 2 m/s
        // end state t is ignored
        State goal = new State(0, 5.0, 5.0, 0.0, 0.0); // Stop at (5, 5)

        // Obstacle wall at x = 2.5, y < 3.5
        MapR2 map = (p) -> !(Math.abs(p.getX() - 2.5) < 0.3 && p.getY() < 3.5);

        HybridAStar solver = new HybridAStar(map);
        List<TimedControlR2> trajectory = solver.findPath(start, goal);
        System.out.println("Waypoints found: " + trajectory.size());
        for (TimedControlR2 s : trajectory) {
            System.out.printf("t %.2f p (%.2f, %.2f) v (%.2f, %.2f) a (%.2f %.2f)%n",
                    s.time(),
                    s.control().x().x(), s.control().y().x(),
                    s.control().x().v(), s.control().y().v(),
                    s.control().x().a(), s.control().y().a());
        }
    }

    @Test
    void test1() {

        State start = new State(0, 2.0, 3.5, 0.0, 0.0);
        // end state t is ignored
        State goal = new State(0, 14.0, 4.5, 0.0, 0.0);

        MapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);

        HybridAStar solver = new HybridAStar(map);
        List<TimedControlR2> trajectory = solver.findPath(start, goal);
        System.out.println("Waypoints found: " + trajectory.size());
        for (TimedControlR2 s : trajectory) {
            System.out.printf("t %.2f p (%.2f, %.2f) v (%.2f, %.2f) a (%.2f %.2f)%n",
                    s.time(),
                    s.control().x().x(), s.control().y().x(),
                    s.control().x().v(), s.control().y().v(),
                    s.control().x().a(), s.control().y().a());
        }
    }

    @Test
    void testPerformance() {

        State start = new State(0, 2.0, 3.5, 0.0, 0.0);
        // end state t is ignored
        State goal = new State(0, 14.0, 4.5, 0.0, 0.0);

        MapR2 map = new JordanCurveMapR2(Grid2026.m_boundary, Grid2026.m_obstacles);

        HybridAStar solver = new HybridAStar(map);

        List<TimedControlR2> trajectory = new ArrayList<>();
        int N = 100;
        long t0 = System.nanoTime();

        for (int i = 0; i < N; ++i) {
            trajectory = solver.findPath(start, goal);
        }
        long t1 = System.nanoTime();
        System.out.printf("ET (sec) %f\n", (t1 - t0) / (1e9 * N));
        System.out.println("Waypoints found: " + trajectory.size());
        for (TimedControlR2 s : trajectory) {
            System.out.printf("t %.2f p (%.2f, %.2f) v (%.2f, %.2f) a (%.2f %.2f)%n",
                    s.time(),
                    s.control().x().x(), s.control().y().x(),
                    s.control().x().v(), s.control().y().v(),
                    s.control().x().a(), s.control().y().a());
        }

    }

}
