// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import java.io.File;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.trajectory.SwerveSample;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Field view that shows the robot, the active PathPlanner path and the active Choreo trajectory */
    private final Field2d autoField = new Field2d();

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
     * ONE chooser ("Auto Mode") for BOTH libraries, filled AUTOMATICALLY at startup from the
     * files deployed to the robot:
     *   "PP Auto: X"   <- deploy/pathplanner/autos/X.auto
     *   "PP Path: X"   <- deploy/pathplanner/paths/X.path   (reset odometry + follow the path)
     *   "Choreo: X"    <- deploy/choreo/X.traj              (reset odometry + follow the trajectory)
     * Make a path in either GUI, save, deploy -> it shows up in Elastic. No code changes needed.
     */
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();
    private int ppAutoCount, ppPathCount, choreoCount;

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

        buildAutoChooser();

        SmartDashboard.putData("Auto Mode", autoChooser);
        SmartDashboard.putData("Auto Field", autoField);

        configureBindings();

        // Warmup both libraries to avoid Java pauses the first time a path runs
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
        CommandScheduler.getInstance().schedule(choreoFactory.warmupCmd());
    }

    /** Fills the chooser with every PathPlanner auto, PathPlanner path and Choreo trajectory. */
    private void buildAutoChooser() {
        autoChooser.setDefaultOption("Do Nothing", Commands.none().withName("Do Nothing"));

        // 1) PathPlanner autos (.auto)
        for (String name : sorted(AutoBuilder.getAllAutoNames())) {
            try {
                autoChooser.addOption("PP Auto: " + name, new PathPlannerAuto(name));
                ppAutoCount++;
            } catch (Exception e) {
                DriverStation.reportWarning("Skipping PathPlanner auto '" + name + "': " + e.getMessage(), false);
            }
        }

        // 2) PathPlanner paths (.path) - each one runnable on its own
        for (String name : listDeployFiles("pathplanner/paths", ".path")) {
            try {
                PathPlannerPath.fromPathFile(name); // validate now so a broken file is reported at startup
                autoChooser.addOption("PP Path: " + name, ppPathCommand(name));
                ppPathCount++;
            } catch (Exception e) {
                DriverStation.reportWarning("Skipping PathPlanner path '" + name + "': " + e.getMessage(), false);
            }
        }

        // 3) Choreo trajectories (.traj)
        for (String name : listDeployFiles("choreo", ".traj")) {
            var traj = Choreo.<SwerveSample>loadTrajectory(name);
            if (traj.isEmpty() || traj.get().samples().isEmpty()) {
                DriverStation.reportWarning("Skipping Choreo trajectory '" + name
                    + "': could not load it or it has no samples (press Generate in Choreo and save)", false);
                continue;
            }
            addChoreoRoutine("Choreo: " + name, () -> choreoRoutines.followTrajectory(name));
            choreoCount++;
        }

        // 4) Custom multi-step Choreo routines from AutoRoutines go here, e.g.:
        // addChoreoRoutine("Choreo Routine: L then Simple", choreoRoutines::lThenSimple);

        System.out.printf("[Auto] Chooser loaded %d PathPlanner autos, %d PathPlanner paths, %d Choreo trajectories%n",
            ppAutoCount, ppPathCount, choreoCount);
    }

    /**
     * Resets odometry to the path's start pose, then follows the path (both mirrored on Red).
     * Built when auto starts so the alliance color is current.
     */
    private Command ppPathCommand(String name) {
        return Commands.defer(() -> {
            try {
                PathPlannerPath path = PathPlannerPath.fromPathFile(name);
                // Blue-side start pose. AutoBuilder.resetOdom() and followPath() both
                // mirror for the Red alliance themselves, so do NOT flip it here.
                Pose2d start = path.getStartingHolonomicPose()
                    .orElse(path.getPathPoses().get(0));
                return AutoBuilder.resetOdom(start).andThen(AutoBuilder.followPath(path));
            } catch (Exception e) {
                DriverStation.reportError("Failed to load PathPlanner path '" + name + "': " + e.getMessage(), false);
                return Commands.none();
            }
        }, Set.of(drivetrain)).withName("PP Path: " + name);
    }

    /**
     * Adds a Choreo routine to the shared chooser. The routine is rebuilt every time
     * auto starts (Commands.defer), so it can be run any number of times without
     * restarting robot code.
     */
    private void addChoreoRoutine(String name, Supplier<AutoRoutine> routine) {
        autoChooser.addOption(name, Commands.defer(() -> routine.get().cmd(), Set.of()).withName(name));
    }

    /** Names (without extension) of the files in a deploy sub-folder, sorted. */
    private static List<String> listDeployFiles(String folder, String extension) {
        File[] files = new File(Filesystem.getDeployDirectory(), folder)
            .listFiles((dir, n) -> n.endsWith(extension));
        if (files == null) return List.of();
        return sorted(Arrays.stream(files)
            .map(f -> f.getName().substring(0, f.getName().length() - extension.length()))
            .toList());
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

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        joystick.povUp().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
        );
        joystick.povDown().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
        );

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(state -> {
            logger.telemeterize(state);
            autoField.setRobotPose(state.Pose);
        });
    }

    public Command getAutonomousCommand() {
        /* Run the auto selected in "Auto Mode" (PathPlanner or Choreo) */
        return autoChooser.getSelected();
    }
}
