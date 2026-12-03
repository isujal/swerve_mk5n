package frc.robot.commands;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.commands.sequences.IntakeSeq;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

/**
 * SHOOTING MECHANISMS (everything except driving). Runs while the button is held.
 *
 *   initialize : intake to shooting position, flywheel spins up, feeder OFF
 *   execute    : hood angle = hoodAngle supplier (vision table, or a fixed angle)
 *                when flywheel at speed AND hood at angle AND robot aimed -> start feeding
 *                (only if feeding is allowed; once feeding starts it keeps feeding)
 *   end        : same as your ShootSeq end: flywheel off, hood home, intake back out
 *
 * The SAME class is used for:
 *   - Vision Prep  : hood from vision, allowFeed = false (spin up + aim, no shooting)
 *   - Vision Shoot : hood from vision, allowFeed = true
 *   - Manual Shoot : hood fixed 20 deg, aimed check always true (your old ShootSeq, backup)
 */
public class VisionShootCommand extends Command {

    /* Same numbers as your ShootSeq */
    public static final double PIVOT_SHOOT_DEG = 50.0;
    public static final double ROLLER_SPEED = 175.0;
    public static final double INDEXER_RPM = 5000.0;
    public static final double FEEDER_RPM = 4200.0;

    private final Intake intake;
    private final Shooter shooter;
    private final Hood hood;
    private final Indexer indexer;
    private final DoubleSupplier hoodAngleDeg;
    private final BooleanSupplier aimed;
    private final boolean allowFeed;

    private boolean feeding;

    public VisionShootCommand(Intake intake, Shooter shooter, Hood hood, Indexer indexer,
                              DoubleSupplier hoodAngleDeg, BooleanSupplier aimed,
                              boolean allowFeed) {
        this.intake = intake;
        this.shooter = shooter;
        this.hood = hood;
        this.indexer = indexer;
        this.hoodAngleDeg = hoodAngleDeg;
        this.aimed = aimed;
        this.allowFeed = allowFeed;
        addRequirements(intake, shooter, hood, indexer);
    }

    @Override
    public void initialize() {
        feeding = false;
        intake.setPivotDeg(PIVOT_SHOOT_DEG);
        intake.setRollerSpeed(ROLLER_SPEED);
        shooter.setRPM(ShotCalculator.SHOOTER_RPM);
        indexer.stopAll();
    }

    @Override
    public void execute() {
        // Hood follows the distance EVERY loop, so it keeps up while the robot moves.
        hood.setAngle(hoodAngleDeg.getAsDouble());

        boolean ready = shooter.isAtSpeed(ShotCalculator.RPM_TOLERANCE)
            && hood.isAtTarget()
            && aimed.getAsBoolean();

        if (allowFeed && ready && !feeding) {
            feeding = true; // latch: once started, keep feeding until the button is released
            indexer.setIndexerRPM(INDEXER_RPM);
            indexer.setFeederRPM(FEEDER_RPM);
        }

        SmartDashboard.putBoolean("Shot/Ready", ready);
        SmartDashboard.putBoolean("Shot/Feeding", feeding);
    }

    @Override
    public void end(boolean interrupted) {
        feeding = false;
        SmartDashboard.putBoolean("Shot/Ready", false);
        SmartDashboard.putBoolean("Shot/Feeding", false);

        shooter.stop();
        hood.goHome();
        indexer.stopAll();
        intake.setPivotDeg(IntakeSeq.PIVOT_DEPLOY_DEG);
        intake.setRollerSpeed(ROLLER_SPEED);
    }

    @Override
    public boolean isFinished() {
        return false; // runs while the button is held
    }
}
