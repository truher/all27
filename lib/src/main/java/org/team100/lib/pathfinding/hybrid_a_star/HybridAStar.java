package org.team100.lib.pathfinding.hybrid_a_star;

import java.util.HashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

import org.team100.lib.geometry.r2.AccelerationR2;
import org.team100.lib.pathfinding.MapR2;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.ControlR2;
import org.wpilib.math.geometry.Translation2d;

/**
 * Hybrid A-Star
 *
 * Like A-star but with two differences:
 * 
 * * kinodynamic state (position, velocity, in R2) at full resolution
 * * 4-dimensional discretization for scoring and mapping
 * 
 * So it has a much larger space to explore, and it is dynamically
 * reasonable. It can fail to find a solution, and it takes a long
 * time relative to position-only A-star.
 * 
 * see https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf
 */
public class HybridAStar {
    private static final boolean DEBUG = false;

    // Tuning & Physics Constants
    // Time step (seconds) has a very large impact on runtime
    private static final double DT = 0.25;
    // Max velocity (m/s)
    private static final double MAX_VEL = 4.0;
    // Max acceleration (m/s^2)
    private static final double MAX_ACCEL = 8.0;

    // goal tolerance doesn't make that much difference to
    // runtime. It should certainly be more than (or equal to)
    // the grid size. (See GridKey)
    // Goal position tolerance (meters)
    private static final double GOAL_POS_TOL = 0.5;
    // Goal velocity tolerance (m/s)
    private static final double GOAL_VEL_TOL = 0.5;
    // segment steps to check
    // segment checking takes a very long time; use a step count
    // such that the step is smaller than the obstacles
    // TODO: maybe make it velocity dependent?
    private static final int OBSTACLE_CHECK_STEPS = 1;

    private final MapR2 map;
    private final List<AccelerationR2> accelOptions;

    public HybridAStar(MapR2 map) {
        this.map = map;
        // the number of options has a very strong influence on runtime.
        // omitting the diagonals makes it take weird paths sometimes.
        accelOptions = List.of(
                // coasting
                new AccelerationR2(0, 0),
                // cardinal directions
                new AccelerationR2(-MAX_ACCEL, 0),
                new AccelerationR2(MAX_ACCEL, 0),
                new AccelerationR2(0, -MAX_ACCEL),
                new AccelerationR2(0, MAX_ACCEL),
                // diagonals
                new AccelerationR2(-MAX_ACCEL / Math.sqrt(2), -MAX_ACCEL / Math.sqrt(2)),
                new AccelerationR2(MAX_ACCEL / Math.sqrt(2), -MAX_ACCEL / Math.sqrt(2)),
                new AccelerationR2(-MAX_ACCEL / Math.sqrt(2), MAX_ACCEL / Math.sqrt(2)),
                new AccelerationR2(MAX_ACCEL / Math.sqrt(2), MAX_ACCEL / Math.sqrt(2)));
    }

    public List<TimedControlR2> findPath(State start, State end) {
        if (map.blocked(start.translation())) {
            if (DEBUG)
                System.out.println("start is blocked");
            return List.of();
        }
        if (map.blocked(end.translation())) {
            if (DEBUG)
                System.out.println("end is blocked");
            return List.of();
        }

        /** Nodes yet to evaluate */
        PriorityQueue<Node> openSet = new PriorityQueue<>();
        /** The lowest cost found for each grid point */
        Map<GridKey, Double> bestGCost = new HashMap<>();

        Node startNode = new Node(start, null, 0.0, heuristic(start, end), 0, 0);
        openSet.add(startNode);
        bestGCost.put(new GridKey(start), 0.0);

        while (!openSet.isEmpty()) {
            Node current = openSet.poll();
            if (DEBUG)
                System.out.printf("current %s\n", current);
            if (isGoalReached(current.state, end)) {
                return reconstructPath(current);
            }

            for (AccelerationR2 a : accelOptions) {
                if (DEBUG)
                    System.out.printf("a %s\n", a);
                State nextState = integrate(current.state, a.x(), a.y(), DT);
                if (Math.hypot(nextState.vx, nextState.vy) > MAX_VEL) {
                    if (DEBUG)
                        System.out.println("max velocity exceeded");
                    continue;
                }

                if (!isSegmentSafe(current.state, nextState, map)) {
                    if (DEBUG)
                        System.out.println("segment collision");
                    continue;
                }

                // Cost is time elapsed + small penalty for control effort (smooths trajectory)
                double effortPenalty = 0.05 * Math.hypot(a.x(), a.y()) * DT;
                double tentativeG = current.gCost + DT + effortPenalty;

                GridKey key = new GridKey(nextState);
                if (tentativeG < bestGCost.getOrDefault(key, Double.POSITIVE_INFINITY)) {
                    bestGCost.put(key, tentativeG);
                    double f = tentativeG + heuristic(nextState, end);
                    openSet.add(new Node(nextState, current, tentativeG, f, a.x(), a.y()));
                }
            }
        }
        if (DEBUG)
            System.out.println("ran out of nodes");
        return List.of();
    }

    // Kinematic integration (constant acceleration over dt)
    private static State integrate(State s, double ax, double ay, double dt) {
        double nextVx = s.vx + ax * dt;
        double nextVy = s.vy + ay * dt;
        double nextX = s.x + s.vx * dt + 0.5 * ax * dt * dt;
        double nextY = s.y + s.vy * dt + 0.5 * ay * dt * dt;
        return new State(s.t + dt, nextX, nextY, nextVx, nextVy);
    }

    // Sub-sample the motion step to prevent tunneling through thin walls
    private static boolean isSegmentSafe(State s0, State s1, MapR2 map) {
        // step backwards so that the first step checks the endpoint.
        for (int i = OBSTACLE_CHECK_STEPS; i > 0; i--) {
            double t = (double) i / OBSTACLE_CHECK_STEPS;
            Translation2d p = s0.translation().plus(
                    s1.translation().minus(s0.translation())
                            .times(t));
            if (map.blocked(p))
                return false;
        }
        return true;
    }

    // Time-to-go heuristic accounting for distance and required velocity change
    private static double heuristic(State current, State goal) {
        double dist = Math.hypot(goal.x - current.x, goal.y - current.y);
        double timeByDist = dist / MAX_VEL;

        double dv = Math.hypot(goal.vx - current.vx, goal.vy - current.vy);
        double timeByVel = dv / MAX_ACCEL;

        // Taking max ensures admissibility while respecting braking time near the goal
        return Math.max(timeByDist, timeByVel);
    }

    private static boolean isGoalReached(State current, State goal) {
        double posError = Math.hypot(goal.x - current.x, goal.y - current.y);
        double velError = Math.hypot(goal.vx - current.vx, goal.vy - current.vy);
        return posError <= GOAL_POS_TOL && velError <= GOAL_VEL_TOL;
    }

    private static List<TimedControlR2> reconstructPath(Node goalNode) {
        LinkedList<TimedControlR2> path = new LinkedList<>();
        Node curr = goalNode;
        while (curr != null) {
            State state = curr.state;
            path.addFirst(new TimedControlR2(new ControlR2(
                    new ControlR1(state.x, state.vx, curr.ax),
                    new ControlR1(state.y, state.vy, curr.ay)), state.t));
            curr = curr.parent;
        }
        return path;
    }

}
