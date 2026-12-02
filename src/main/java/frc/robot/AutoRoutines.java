package frc.robot;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

/**
 * Choreo auto routines.
 *
 * Every .traj file in src/main/deploy/choreo is added to the auto chooser automatically
 * through {@link #followTrajectory(String)}, so you do NOT need to touch this file to run a
 * single trajectory. Add a method here only for multi-step routines (chaining trajectories,
 * running mechanisms at event markers, etc.) and register it in RobotContainer with
 * addChoreoRoutine(...).
 */
public class AutoRoutines {
    private final AutoFactory m_factory;

    public AutoRoutines(AutoFactory factory) {
        m_factory = factory;
    }

    /**
     * Resets odometry to the start of the trajectory, then follows it.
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
