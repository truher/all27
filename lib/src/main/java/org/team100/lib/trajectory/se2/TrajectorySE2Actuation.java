package org.team100.lib.trajectory.se2;

import java.util.List;

import org.team100.lib.state.ControlSE2;
import org.wpilib.math.geometry.Pose2d;

/** The parts of TrajectorySE2 useful for actuation. */
public interface TrajectorySE2Actuation {

    /** Full control for actuation */
    ControlSE2 sampleControl(double t);

    /** For visualization */
    List<Pose2d> getPoses();

    /** For computing distance to goal */
    ControlSE2 getLastControl();

    /** Time is at or beyond the trajectory duration. */
    boolean isDone(double timeS);

    /** end time minus start time */
    double duration();
}
