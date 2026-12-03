package frc.robot.commands.sequences;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

/** INTAKE MODE (your original IntakeSeq): pivot out, roller on, shooter/feeder off, hood home. */
public class IntakeSeq extends Command {

    public static final double PIVOT_DEPLOY_DEG = 120.0;
    public static final double ROLLER_SPEED = 175.0;

    private final Intake intake;
    private final Shooter shooter;
    private final Hood hood;
    private final Indexer indexer;

    public IntakeSeq(Intake intake, Shooter shooter, Hood hood, Indexer indexer) {
        this.intake = intake;
        this.shooter = shooter;
        this.hood = hood;
        this.indexer = indexer;
        addRequirements(intake, shooter, hood, indexer);
    }

    @Override
    public void initialize() {
        shooter.stop();
        hood.goHome();
        indexer.stopAll();
        intake.setPivotDeg(PIVOT_DEPLOY_DEG);
        intake.setRollerSpeed(ROLLER_SPEED);
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopRoller();
        shooter.stop();
        indexer.stopAll();
    }

    @Override
    public boolean isFinished() {
        return false; // stays in intake mode until another mode replaces it
    }
}
