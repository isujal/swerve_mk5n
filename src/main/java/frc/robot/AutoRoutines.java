package frc.robot;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

/**
 * Choreo auto routines.
 *
 * Choreo has no "auto" files, so each AUTO is a method here. Trajectories (.traj in
 * src/main/deploy/choreo) are only paths; they appear in the auto chooser only through
 * a routine that you register in RobotContainer.buildAutoChooser() with addChoreoRoutine(...).
 */
public class AutoRoutines {
    private final AutoFactory m_factory;

    public AutoRoutines(AutoFactory factory) {
        m_factory = factory;
    }

    /**
     * Helper: resets odometry to the start of the trajectory, then follows it.
     *
     * @param trajName trajectory name in Choreo (= .traj file name without the extension)
     */
    public AutoRoutine followTrajectory(String trajName) {
        final AutoRoutine routine = m_factory.newRoutine(trajName);
        final AutoTrajectory traj = routine.trajectory(trajName);

        routine.active().onTrue(
            traj.resetOdometry()   // put the robot at the start of the trajectory
                .andThen(traj.cmd())
        );
        return routine;
    }

    /** Auto: follow deploy/choreo/LPath.traj, (3, 6) -> (5, 6) -> (5, 4). */
    public AutoRoutine lPathAuto() {
        return followTrajectory("LPath");
    }

    /** Auto: follow deploy/choreo/SimplePath.traj. */
    public AutoRoutine simplePathAuto() {
        return followTrajectory("SimplePath");
    }

    /*
     * Example of a custom multi-step routine (uncomment and register it in RobotContainer):
     *
     * public AutoRoutine lThenSimple() {
     *     final AutoRoutine routine = m_factory.newRoutine("L then Simple");
     *     final AutoTrajectory a = routine.trajectory("LPath");
     *     final AutoTrajectory b = routine.trajectory("SimplePath");
     *     routine.active().onTrue(a.resetOdometry().andThen(a.cmd()));
     *     a.done().onTrue(b.cmd());                     // start b when a ends
     *     // a.atTime("intake").onTrue(intake.runCmd()); // "intake" = event marker set in Choreo
     *     return routine;
     * }
     */
}
