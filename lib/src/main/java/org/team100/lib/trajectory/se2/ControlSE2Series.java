package org.team100.lib.trajectory.se2;

import java.util.ArrayList;
import java.util.List;

import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateUtil;
import org.wpilib.math.geometry.Pose2d;

/** Just the control part of a trajectory */
public class ControlSE2Series implements TrajectorySE2Actuation {

    /** Must be in time order. */
    private final List<TimedControlSE2> m_controls;

    public ControlSE2Series(List<TimedControlSE2> controls) {
        m_controls = controls;
    }

    @Override
    public ControlSE2 sampleControl(double t) {
        if (m_controls.isEmpty())
            throw new IllegalStateException("empty trajectory");
        if (t >= duration()) {
            return last().c();
        }
        if (t <= 0) {
            return first().c();
        }
        for (int i0 = 0; i0 < length() - 1; ++i0) {
            int i1 = i0 + 1;
            TimedControlSE2 ceil = get(i1);

            if (ceil.t() >= t) {
                TimedControlSE2 floor = get(i0);
                double span = ceil.t() - floor.t();
                if (Math.abs(span) <= 1e-12) {
                    return ceil.c();
                }
                double delta_t = t - floor.t();
                return StateUtil.interpolate(
                        floor, ceil, delta_t).c();
            }

        }
        throw new IllegalStateException("impossible trajectory: "
                + toString());
    }

    @Override
    public List<Pose2d> getPoses() {
        List<Pose2d> poses = new ArrayList<>();
        for (TimedControlSE2 c : m_controls) {
            poses.add(c.c().pose());
        }
        return poses;
    }

    public ControlSE2 getLastControl() {
        TimedControlSE2 last = last();
        if (last == null)
            return null;
        return last.c();
    }

    @Override
    public boolean isDone(double timeS) {
        return timeS > duration();
    }

    @Override
    public double duration() {
        TimedControlSE2 last = last();
        if (last == null)
            return 0;
        return last.t();
    }

    private TimedControlSE2 first() {
        if (m_controls.isEmpty())
            return null;
        return m_controls.get(0);
    }

    private TimedControlSE2 last() {
        if (m_controls.isEmpty())
            return null;
        return m_controls.get(m_controls.size() - 1);
    }

    private int length() {
        return m_controls.size();
    }

    private TimedControlSE2 get(int i) {
        return m_controls.get(i);
    }
}
