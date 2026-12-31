package org.team100.lib.reference.se2;

import org.team100.lib.coherence.Takt;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.geometry.Metrics;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.BooleanLogger;
import org.team100.lib.logging.LoggerFactory.ControlSE2Logger;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.StateSE2Logger;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateSE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;

/** Produces references based on a trajectory. */
public class TrajectoryReferenceSE2 implements ReferenceSE2 {
    private final TrajectorySE2Actuation m_trajectory;
    private final StateSE2Logger m_log_current;
    private final ControlSE2Logger m_log_next;
    private final BooleanLogger m_log_done;
    private final StateSE2Logger m_log_goal;
    private final DoubleLogger m_logToGo;
    private final DoubleLogger m_log_progress;
    private double m_startTimeS;

    public TrajectoryReferenceSE2(
            LoggerFactory parent,
            TrajectorySE2Actuation trajectory) {
        LoggerFactory log = parent.type(this);
        m_trajectory = trajectory;
        m_log_progress = log.doubleLogger(Level.TRACE, "progress");
        m_log_current = log.StateSE2Logger(Level.TRACE, "current");
        m_log_next = log.controlSE2Logger(Level.TRACE, "next");
        m_log_done = log.booleanLogger(Level.TRACE, "done");
        m_log_goal = log.StateSE2Logger(Level.TRACE, "goal");
        m_logToGo = log.doubleLogger(Level.TRACE, "to go");
    }

    /** Ignores the measurement, resets the trajectory timer. */
    @Override
    public void initialize(StateSE2 measurement) {
        m_startTimeS = Takt.get();
    }

    @Override
    public StateSE2 current() {
        StateSE2 current = m_trajectory.sampleControl(progress()).state();
        m_log_current.log(() -> current);
        return current;
    }

    @Override
    public ControlSE2 next() {
        ControlSE2 next = m_trajectory.sampleControl(progress() + TimedRobot100.LOOP_PERIOD_S);
        m_log_next.log(() -> next);
        return next;
    }

    @Override
    public boolean done() {
        boolean done = m_trajectory.isDone(progress());
        m_log_done.log(() -> done);
        return done;
    }

    @Override
    public StateSE2 goal() {
        ControlSE2 lastControl = m_trajectory.getLastControl();
        if (lastControl == null)
            return null;
        StateSE2 goal = lastControl.state();
        m_log_goal.log(() -> goal);
        return goal;
    }

    @Override
    public double toGo() {
        ControlSE2 lastControl = m_trajectory.getLastControl();
        if (lastControl == null)
            return 0;
        StateSE2 goal = lastControl.state();
        double l2 = Metrics.l2Norm(goal.minus(current()));
        m_logToGo.log(() -> l2);
        return l2;
    }

    ///////////////////////////////////////

    private double progress() {
        double progress = Takt.get() - m_startTimeS;
        m_log_progress.log(() -> progress);
        return progress;
    }
}
