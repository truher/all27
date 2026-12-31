package org.team100.lib.subsystems.se2.commands.helper;

import org.team100.lib.controller.se2.ControllerSE2;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.reference.se2.ReferenceSE2;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateSE2;
import org.team100.lib.state.VelocityControlSE2;
import org.team100.lib.subsystems.se2.VelocitySubsystemSE2;

/**
 * Actuates a *velocity* subsystem based on a *positional* reference.
 * 
 * The lifespan of this object is intended to be a single "playback" of a
 * trajectory, so create it in Command.initialize().
 */
public class VelocityReferenceControllerSE2 extends ReferenceControllerSE2 {
    private final VelocitySubsystemSE2 m_subsystem;
    private final ControllerSE2 m_controller;

    /**
     * Call this from Command.initialize().
     */
    public VelocityReferenceControllerSE2(
            LoggerFactory parent,
            VelocitySubsystemSE2 subsystem,
            ControllerSE2 controller,
            ReferenceSE2 reference) {
        super(parent, subsystem, reference);
        m_subsystem = subsystem;
        m_controller = controller;
        // initialize here so that the "done" state knows about the clock
        m_controller.init();
        m_reference.initialize(subsystem.getState());
    }

    /**
     * This should be called in Command.execute().
     */
    public void execute() {
        try {
            StateSE2 measurement = m_subsystem.getState();
            StateSE2 current = m_reference.current();
            ControlSE2 next = m_reference.next();
            // u represents the time from now until now+dt, so it's also
            // what the mechanism should be doing at the next time step
            VelocityControlSE2 u = m_controller.calculate(
                    measurement, current, next);
            m_subsystem.set(u);
            log();
        } catch (IllegalStateException ex) {
            // This happens when the trajectory generator produces an empty trajectory.
            System.out.println("VelocityReferenceControllerSE2.execute() failed");
            ex.printStackTrace();
        }
    }

    public boolean isDone() {
        return m_reference.done() && m_controller.atReference();
    }
}
