package frc.robot.commands.sequences;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

/** HOME (your original InitSeq): pivot home (0 deg), everything off, hood home. Finishes immediately. */
public class InitSeq extends Command {

    private final Intake intake;
    private final Shooter shooter;
    private final Hood hood;
    private final Indexer indexer;

    public InitSeq(Intake intake, Shooter shooter, Hood hood, Indexer indexer) {
        this.intake = intake;
        this.shooter = shooter;
        this.hood = hood;
        this.indexer = indexer;
        addRequirements(intake, shooter, hood, indexer);
    }

    @Override
    public void initialize() {
        intake.setPivotDeg(Intake.PIVOT_HOME_DEG);
        intake.stopRoller();
        shooter.stop();
        hood.goHome();
        indexer.stopAll();
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
