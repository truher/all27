package org.team100.lib.pathfinding.hybrid_a_star;

import org.junit.jupiter.api.Test;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateSE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class HybridAStarTrajectoryTest {
    @Test
    void test0() {
        HybridAStarTrajectory hast = new HybridAStarTrajectory(() -> new Translation2d(14, 4.5));
        TrajectorySE2Actuation traj = hast.apply(
                new StateSE2(new Pose2d(2.0, 3.5, Rotation2d.ZERO)));
        for (double t = 0; t < 4; t += 0.1) {
            ControlSE2 c = traj.sampleControl(t);
            System.out.printf("%f %s\n", t, c);
        }
    }
}
