package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.PriorityQueue;

public class ThetaStar {
    private static final boolean DEBUG = false;
    /** Nearest neighbors, eight directions (like a queen) */
    private static final int[][] DIRS = {
            { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 },
            { -1, -1 }, { -1, 1 }, { 1, -1 }, { 1, 1 }
    };

    final Grid grid;
    private final Visible visible;

    public ThetaStar(Grid grid, Visible visible) {
        this.grid = grid;
        this.visible = visible;
    }

    public List<Point> search(int startX, int startY, int endX, int endY) {
        if (grid.blocked(startX, startY)) {
            if (DEBUG)
                System.out.println("Start is blocked");
            return List.of();
        }
        if (grid.blocked(endX, endY)) {
            if (DEBUG)
                System.out.println("End is blocked");
            return List.of();
        }
        // Nodes are updated during the search.
        Node[][] nodes = Node.nodes(grid.rows(), grid.cols());

        // Queue of possible nodes, ranked by cost.
        PriorityQueue<Node> open = new PriorityQueue<>();

        Node start = nodes[startY][startX];
        Node goal = nodes[endY][endX];

        start.g = 0;
        start.h = Node.heuristic(start, goal);
        start.parent = start;
        open.add(start);

        while (!open.isEmpty()) {
            // Take the lowest-cost element left.
            Node current = open.poll();
            if (current == goal) {
                // We're done.
                return makePath(goal);
            }
            if (current.closed) {
                // Don't compute twice.
                continue;
            }
            current.closed = true;
            for (int[] dir : DIRS) {
                int nx = current.x + dir[0];
                int ny = current.y + dir[1];
                if (grid.blocked(nx, ny)) {
                    // Can't occupy this cell.
                    continue;
                }
                Node neighbor = nodes[ny][nx];
                if (neighbor.closed) {
                    // Don't compute twice.
                    continue;
                }
                update(current, neighbor, goal, open);
            }
        }
        // We ran out of nodes without finding the goal.
        return Collections.emptyList();
    }

    private void update(Node current, Node neighbor, Node goal, PriorityQueue<Node> open) {
        Node parent = current.parent;

        if (parent != null && visible.visible(grid, parent.x, parent.y, neighbor.x, neighbor.y)) {
            // shortcut: update using parent
            updateNeighbor(parent, neighbor, goal, open);
        } else {
            // normal a-star: update using current
            updateNeighbor(current, neighbor, goal, open);
        }
    }

    private void updateNeighbor(Node other, Node neighbor, Node goal, PriorityQueue<Node> open) {
        double newG = other.g + Node.distance(other, neighbor);
        if (newG < neighbor.g) {
            neighbor.g = newG;
            neighbor.parent = other;
            neighbor.h = Node.heuristic(neighbor, goal);
            // removing and adding resorts the modified element.
            open.remove(neighbor);
            open.add(neighbor);
        }
    }

    /** Walk backwards from the goal through the parent relations. */
    private List<Point> makePath(Node goal) {
        List<Point> path = new ArrayList<>();
        Node curr = goal;
        while (curr != null && curr.parent != curr) {
            path.add(new Point(curr.x, curr.y));
            curr = curr.parent;
        }
        if (curr != null) {
            path.add(new Point(curr.x, curr.y));
        }
        Collections.reverse(path);
        return path;
    }
}
