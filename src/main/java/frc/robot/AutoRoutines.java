package frc.robot;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

/**
 * Choreo auto routines.
 *
 * Each routine loads one or more trajectories from src/main/deploy/choreo/<name>.traj.
 * The name passed to routine.trajectory(...) must match the trajectory name in Choreo
 * (which is also the .traj file name without the extension).
 */
public class AutoRoutines {
    private final AutoFactory m_factory;

    public AutoRoutines(AutoFactory factory) {
        m_factory = factory;
    }

    /** Follows deploy/choreo/SimplePath.traj. */
    public AutoRoutine simplePathAuto() {
        final AutoRoutine routine = m_factory.newRoutine("SimplePath Auto");
        final AutoTrajectory simplePath = routine.trajectory("SimplePath");

        routine.active().onTrue(
            simplePath.resetOdometry()
                .andThen(simplePath.cmd())
        );
        return routine;
    }

    /**
     * Follows deploy/choreo/LPath.traj:
     * (3, 6) --> drive +X 2 m --> stop at (5, 6) --> drive -Y 2 m --> (5, 4).
     */
    public AutoRoutine lPathAuto() {
        final AutoRoutine routine = m_factory.newRoutine("LPath Auto");
        final AutoTrajectory lPath = routine.trajectory("LPath");

        routine.active().onTrue(
            lPath.resetOdometry()   // put the robot at the start of the path
                .andThen(lPath.cmd())
        );

        // Example of reacting to the trajectory (e.g. run a mechanism when it finishes):
        // lPath.done().onTrue(someMechanism.doSomethingCmd());
        return routine;
    }
}
