// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;

import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.PathPlannerLogging;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.commands.VisionShootCommand;
import frc.robot.commands.sequences.InitSeq;
import frc.robot.commands.sequences.IntakeSeq;
import frc.robot.generated.TunerConstants;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    private double MaxSpeed = 0.1 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = 0.2 * RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

    /*
     * AIM DRIVE: the driver still moves with the left stick, but the robot ROTATES BY ITSELF
     * to face the hub. TargetDirection is a FIELD angle (BlueAlliance perspective), while the
     * stick stays driver-relative, so it works the same on red and blue.
     */

    private static final double AIM_KP = 5.0;                 // heading P gain (rad/s per rad of error)
    private static final double AIM_MAX_TURN_RAD_PER_SEC = 2.0;
    private final SwerveRequest.FieldCentricFacingAngle aimDrive = new SwerveRequest.FieldCentricFacingAngle()
            .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.BlueAlliance)
            .withHeadingPID(AIM_KP, 0, 0)
            .withMaxAbsRotationalRate(AIM_MAX_TURN_RAD_PER_SEC)
            .withDeadband(MaxSpeed * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Field view that shows the robot, the active PathPlanner path and the active Choreo trajectory */
    private final Field2d autoField = new Field2d();

    /* Localization: Limelight AprilTag vision -> corrects the drivetrain pose. Draws a "Vision" ghost on the field. */
    private final Vision vision = new Vision(drivetrain, autoField.getObject("Vision"));

    /* Mechanisms (hardware from your shooter robot code) */
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private final Hood hood = new Hood();
    private final Indexer indexer = new Indexer();

    /* Pose -> distance -> hood angle, and pose -> aim heading. Draws a "Hub" marker on the field. */
    private final ShotCalculator shotCalc = new ShotCalculator(drivetrain, vision, autoField.getObject("Hub"));

    /* Match dashboard data: battery, match time, every motor's current / temperature / connection */
    private final RobotHealth health = new RobotHealth(drivetrain);

    /** Hood angle for the manual (no vision) backup shot = your old ShootSeq value. */
    /** Home the hood on its hard stop every time teleop starts. */
    private static final boolean HOME_HOOD_ON_TELEOP = true;

    private static final double MANUAL_HOOD_DEG = 20.0;

    /*
     * The same data as typed Pose2d structs under the "Auto" table. Use these in AdvantageScope:
     * struct poses carry their rotation unambiguously (Field2d arrays are x, y, DEGREES).
     */
    private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
    private final StructArrayPublisher<Pose2d> ppPathPub =
        nt.getStructArrayTopic("Auto/PPPath", Pose2d.struct).publish();
    private final StructPublisher<Pose2d> ppTargetPub =
        nt.getStructTopic("Auto/PPTarget", Pose2d.struct).publish();
    private final StructArrayPublisher<Pose2d> choreoTrajPub =
        nt.getStructArrayTopic("Auto/ChoreoTrajectory", Pose2d.struct).publish();

    /* Choreo */
    private final AutoFactory choreoFactory;
    private final AutoRoutines choreoRoutines;

    /*
     * ONE chooser ("Auto Mode") for BOTH libraries. It holds AUTOS ONLY, never bare paths:
     *   "PP Auto: X"  <- deploy/pathplanner/autos/X.auto  (added automatically)
     *   "Choreo: X"   <- a routine in AutoRoutines.java registered in buildAutoChooser()
     */
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    public RobotContainer() {
        /* ---------- PathPlanner (AutoBuilder is configured in CommandSwerveDrivetrain) ---------- */

        // Draw the PathPlanner path currently being followed + its target pose on the field
        PathPlannerLogging.setLogActivePathCallback(poses -> {
            autoField.getObject("PP Path").setPoses(poses);
            ppPathPub.set(poses.toArray(new Pose2d[0]));
        });
        PathPlannerLogging.setLogTargetPoseCallback(pose -> {
            autoField.getObject("PP Target").setPose(pose);
            ppTargetPub.set(pose);
        });

        /* ---------- Choreo ---------- */
        // The logger draws the Choreo trajectory on the field while it runs and clears it when done
        choreoFactory = drivetrain.createAutoFactory((traj, isStart) -> {
            if (isStart) {
                autoField.getObject("Choreo Traj").setPoses(traj.getPoses());
                choreoTrajPub.set(traj.getPoses());
            } else {
                autoField.getObject("Choreo Traj").setPoses();
                choreoTrajPub.set(new Pose2d[0]);
            }
        });
        choreoRoutines = new AutoRoutines(choreoFactory);

        // PathPlanner named commands MUST be registered before the autos are loaded (buildAutoChooser).
        // In the PathPlanner GUI add a "Named Command" block called VisionShoot.
        // NamedCommands.registerCommand("VisionShoot", visionShoot().withTimeout(3.0));
        
        registerNamedCommands();
        buildAutoChooser();

        SmartDashboard.putData("Auto Mode", autoChooser);
        SmartDashboard.putData("Auto Field", autoField);

        configureBindings();

        // Warmup both libraries to avoid Java pauses the first time a path runs
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
        CommandScheduler.getInstance().schedule(choreoFactory.warmupCmd());
    }

    /**
     * Fills the chooser with AUTOS ONLY (never bare paths):
     *   - every PathPlanner .auto file  -> "PP Auto: <name>"   (automatic)
     *   - the Choreo routines listed below -> "Choreo: <name>" (add them by hand)
     */
    private void buildAutoChooser() {
        autoChooser.setDefaultOption("Do Nothing", Commands.none().withName("Do Nothing"));

        // 1) PathPlanner autos: every deploy/pathplanner/autos/*.auto is added automatically.
        //    Paths (.path) are NOT added; put a path inside an auto in the PathPlanner GUI to run it.
        int ppAutoCount = 0;
        for (String name : sorted(AutoBuilder.getAllAutoNames())) {
            try {
                autoChooser.addOption("PP Auto: " + name, new PathPlannerAuto(name));
                ppAutoCount++;
            } catch (Exception e) {
                DriverStation.reportWarning("Skipping PathPlanner auto '" + name + "': " + e.getMessage(), false);
            }
        }

        // 2) Choreo autos: Choreo has no "auto" files, so an auto is a routine in AutoRoutines.java.
        //    Trajectories (.traj) are NOT added on their own; register the routines you want to run here.
        addChoreoRoutine("Choreo: LPath Auto", choreoRoutines::lPathAuto);
        addChoreoRoutine("Choreo: SimplePath Auto", choreoRoutines::simplePathAuto);

        System.out.printf("[Auto] Chooser loaded %d PathPlanner autos, %d Choreo routines%n",
            ppAutoCount, choreoRoutineCount);
    }

    private int choreoRoutineCount = 0;

    /**
     * Adds a Choreo routine to the shared chooser. The routine is rebuilt every time
     * auto starts (Commands.defer), so it can be run any number of times without
     * restarting robot code.
     */
    private void addChoreoRoutine(String name, Supplier<AutoRoutine> routine) {
        autoChooser.addOption(name, Commands.defer(() -> routine.get().cmd(), Set.of()).withName(name));
        choreoRoutineCount++;
    }

    private static List<String> sorted(List<String> names) {
        return names.stream().sorted(String.CASE_INSENSITIVE_ORDER).toList();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        /*
         * ===================== DRIVER CONTROLLER (port 0) =====================
         *  Left stick        drive (field-centric)            | Right stick X  rotate
         *  Left trigger  HOLD  VISION PREP : face hub + hood tracks distance + flywheel spins (no feeding)
         *  Right trigger HOLD  VISION SHOOT: same as prep, and FEEDS automatically when ready
         *  B             HOLD  MANUAL SHOOT: no vision, hood 20 deg, feeds when flywheel ready (backup)
         *  Right bumper  PRESS INTAKE mode (pivot out 120 deg, roller on)
         *  Y             PRESS HOME (pivot 0 deg, everything off)
         *  D-pad up/down       intake pivot +/- 2 deg
         *  A             HOLD  X-brake (wheels in an X, hard to push)
         *  Left bumper   PRESS reset field-centric heading (avoid in matches when vision is working)
         *  D-pad right/left    TEST hood angle +/- 0.5 deg (only used when Shot/Tuning Mode is ON)
         *  Back          PRESS home the hood (robot ENABLED): lowers gently onto the stop, sets 0, goes to home
         * =======================================================================
         * Releasing any HOLD button ends that command, and normal driving comes back by itself
         * (the drivetrain default command), so the teleop flow is never stuck.
         */
        joystick.leftTrigger().whileTrue(visionPrep());
        joystick.rightTrigger().whileTrue(visionShoot());
        joystick.b().whileTrue(manualShoot());

        joystick.rightBumper().onTrue(new IntakeSeq(intake, shooter, hood, indexer));
        joystick.y().onTrue(new InitSeq(intake, shooter, hood, indexer));

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));

        joystick.povUp().onTrue(Commands.runOnce(() -> intake.nudgePivot(0.5), intake));
        joystick.povDown().onTrue(Commands.runOnce(() -> intake.nudgePivot(-0.5), intake));

        joystick.povRight().onTrue(Commands.runOnce(() -> shotCalc.nudgeTestHood(0.5)));
        joystick.povLeft().onTrue(Commands.runOnce(() -> shotCalc.nudgeTestHood(-0.5)));

        joystick.back().onTrue(hood.homeCommand());

        // AUTO HOMING: every time TELEOP starts, the hood finds its hard stop (0 deg) and goes home.
        // Set HOME_HOOD_ON_TELEOP = false to turn this off (Back button still homes by hand).
        if (HOME_HOOD_ON_TELEOP) {
            RobotModeTriggers.teleop().onTrue(hood.homeCommand());
        }

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // SysId (drivetrain characterization) bindings were removed here to free Back/Start.
        // To run SysId again, see the pp_choreo branch RobotContainer.

        drivetrain.registerTelemetry(state -> {
            logger.telemeterize(state);
            autoField.setRobotPose(state.Pose);
        });
    }


        private void registerNamedCommands() {

        NamedCommands.registerCommand("IntakeOn",
                traced("IntakeOn", new InstantCommand(() -> intake.setRollerVoltage(16))
                .alongWith(new InstantCommand(() -> intake.setPivotDeg(-8)))));
        // NamedCommands.registerCommand("IntakeTransfer",
        //         traced("IntakeTransfer", new InstantCommand(() -> intake.setIntakeRollerRPM(300))
        //                 .alongWith(new InstantCommand(() -> intake.setIntakePosition(45)))));
        NamedCommands.registerCommand("Intake Off", traced("Intake Off", new InstantCommand(() -> intake.stopRoller())));
        NamedCommands.registerCommand("FeederOn",
                traced("FeederOn", new InstantCommand(() -> indexer.setIndexerRPM(6000))
                        .alongWith(new InstantCommand(() -> indexer.setFeederRPM(4200)))));
        NamedCommands.registerCommand("FeederOff", traced("FeederOff", new InstantCommand(() -> indexer.stopFeeder())
                .alongWith(new InstantCommand(() -> indexer.stopIndexer()))));

        // NamedCommands.registerCommand("Shooter Command", traced("Shooter Command", new ShooterCommand(shooter)));



    }


        private static Command traced(String name, Command c) {
        return c.beforeStarting(() -> {
            System.out.println("[AUTO] start " + name);
            SmartDashboard.putBoolean("Auto/" + name + " running", true);
        })
                .finallyDo(interrupted -> {
                    System.out.println("[AUTO] end   " + name + (interrupted ? " (cancelled)" : ""));
                    SmartDashboard.putBoolean("Auto/" + name + " running", false);
                });
    }

    /* ===================== SHOOTING COMMANDS ===================== */

    /** Drive with the left stick while the robot automatically turns to face our hub. */
    private Command aimAtHub() {
        return drivetrain.applyRequest(() -> aimDrive
            .withVelocityX(-joystick.getLeftY() * MaxSpeed)
            .withVelocityY(-joystick.getLeftX() * MaxSpeed)
            .withTargetDirection(shotCalc.getAimHeading())
        ).withName("Aim At Hub");
    }

    /** Aim + hood from vision + flywheel, NO feeding. */
    private Command visionPrep() {
        return aimAtHub().alongWith(new VisionShootCommand(intake, shooter, hood, indexer,
            shotCalc::getHoodTargetDeg, shotCalc::isAimed, false)).withName("Vision Prep");
    }

    /** Aim + hood from vision + flywheel, feeds automatically when everything is ready. */
    private Command visionShoot() {
        return aimAtHub().alongWith(new VisionShootCommand(intake, shooter, hood, indexer,
            shotCalc::getHoodTargetDeg, shotCalc::isAimed, true)).withName("Vision Shoot");
    }

    /** Backup without vision: fixed hood angle, driver aims by hand, feeds when flywheel ready. */
    private Command manualShoot() {
        return new VisionShootCommand(intake, shooter, hood, indexer,
            () -> MANUAL_HOOD_DEG, () -> true, true).withName("Manual Shoot");
    }

    public Command getAutonomousCommand() {
        /* Run the auto selected in "Auto Mode" (PathPlanner or Choreo) */
        return autoChooser.getSelected();
    }
}
