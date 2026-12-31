package org.team100.lib.visualization;

import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;

/**
 * Proxy for trajectory function that is also a command
 * that displays the trajectory.
 * 
 * Demonstrates asynchronous computation.
 * 
 * When the command runs, it repeatedly runs the planner in
 * a separate thread, and shows the result in glass.
 * 
 * Because the planner runs in a separate thread, it's ok
 * for it to be slower than one main loop.
 * 
 * The trajectory function picks up the most-recent result, if
 * one exists (i.e. the display command is running).
 */
public class TrajectoryPreview extends Command
        implements Function<Pose2d, TrajectorySE2Actuation> {
    private final Supplier<Pose2d> m_start;
    private final TrajectoryVisualization m_viz;
    private final Function<Pose2d, TrajectorySE2Actuation> m_tf;
    private final ExecutorService m_exec;
    private CompletableFuture<TrajectorySE2Actuation> m_future;
    private TrajectorySE2Actuation m_result;

    public TrajectoryPreview(
            LoggerFactory fieldLogger,
            Function<Pose2d, TrajectorySE2Actuation> tf,
            Supplier<Pose2d> start) {
        m_start = start;
        m_viz = new TrajectoryVisualization(fieldLogger, "autonavigate");
        m_tf = tf;
        m_exec = Executors.newSingleThreadExecutor();
    }

    /** Provide the trajectory to the driver */
    @Override
    public TrajectorySE2Actuation apply(Pose2d p) {
        // If there's a current result, use it.
        if (m_result != null)
            return m_result;
        // Otherwise, plan and wait.
        return m_tf.apply(p);
    }

    @Override
    public void initialize() {
        m_future = plan();
        m_result = null;
    }

    @Override
    public void execute() {
        if (!m_future.isDone()) {
            // Wait for it to finish.
            return;
        }
        // Retrieve the result from the executor thread.
        m_result = m_future.join();
        // Display the result.
        m_viz.setViz(() -> m_result.getPoses());
        // Start the next cycle.
        m_future = plan();
    }

    /**
     * NOTE: the "start" here will be "old" by the time
     * we can use it.
     * TODO: use absolute time, or extrapolate the start
     */
    CompletableFuture<TrajectorySE2Actuation> plan() {
        return CompletableFuture.supplyAsync(
                () -> m_tf.apply(m_start.get()),
                m_exec);
    }

    @Override
    public void end(boolean interrupted) {
        m_viz.clear();
        m_result = null;
    }
}
