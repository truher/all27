package org.team100.lib.pathfinding.theta_star;

class Node implements Comparable<Node> {
    final int x;
    final int y;
    /**
     * Actual cost so far.
     * TODO: include cell cost i.e. traversing the bump is worse than the trench
     */
    double g = Double.POSITIVE_INFINITY;
    /** Estimated cost to goal */
    double h = 0;
    /** Previous node in the path */
    Node parent = null;
    /** True if this node has been evaluated */
    boolean closed;

    Node(int x, int y) {
        this.x = x;
        this.y = y;
    }

    /** Estimated total path cost */
    double f() {
        return g + h;
    }

    /** Sort by f */
    @Override
    public int compareTo(Node other) {
        return Double.compare(this.f(), other.f());
    }

    /** Euclidean distance */
    public static double distance(Node a, Node b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    /** Any admissible heuristic will work here. */
    public static double heuristic(Node a, Node b) {
        return distance(a, b);
    }

    public static Node[][] nodes(int rows, int cols) {
        Node[][] nodes = new Node[rows][cols];
        for (int y = 0; y < rows; y++) {
            for (int x = 0; x < cols; x++) {
                nodes[y][x] = new Node(x, y);
            }
        }
        return nodes;
    }
}