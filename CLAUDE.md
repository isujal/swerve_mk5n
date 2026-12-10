# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

FRC team 9609 robot code (2026 season, WPILib GradleRIO 2026.2.1, Java 17). CTRE Phoenix 6 swerve (Tuner X generated) + a shooter robot (intake, indexer/feeder, hood, flywheel), with Limelight AprilTag localization, PathPlanner and Choreo autos. `PP_CHOREO_GUIDE.md` is the detailed guide for autos, visualization and tuning; read it before changing anything auto-related.

## Commands

Use `./gradlew` (Git Bash) or `gradlew.bat` (PowerShell).

- Build + run all tests: `./gradlew build`
- Tests only: `./gradlew test`
- One test class / method: `./gradlew test --tests frc.robot.ShotCalculatorTest` or `--tests "frc.robot.ShotCalculatorTest.hoodTableInterpolatesAndClamps"`
- Simulate (Sim GUI + DS): `./gradlew simulateJava`
- Deploy to the roboRIO: `./gradlew deploy` (team number comes from `.wpilib/wpilib_preferences.json`; everything under `src/main/deploy/` is copied to `/home/lvuser/deploy`)

Tests: `AutoFilesTest` loads every `.path` and `.traj` in `src/main/deploy`, so a broken or empty path file fails the build. `ShotCalculatorTest` checks the hub centers, aim math and hood table.

## Architecture

`Robot` → `RobotContainer`, which builds every subsystem, the auto chooser and the Xbox bindings (port 0; the full button map is in a comment in `configureBindings()`).

**Pose pipeline.** All shooting and aiming depends on one pose estimate:
- `CommandSwerveDrivetrain` (CTRE `SwerveDrivetrain` + `Subsystem`) owns odometry. It also configures PathPlanner's `AutoBuilder` (`configureAutoBuilder()`) and Choreo's `AutoFactory`/`followPath()`. Both use translation P=10 and rotation P=7.
- `subsystems/Vision` (Limelight name `limelight-centre`) feeds `addVisionMeasurement` every loop. It uses **MegaTag1 when disabled** (it can also fix the heading) and **MegaTag2 when enabled** (heading std dev ignored). It rejects estimates (tags too far, spinning, ambiguous, off-field) and publishes the reason to `Localization/Status`. The camera mount pose is set from code constants and overrides the Limelight web UI. There is a dashboard toggle `Localization/Use Vision`.
- `shooting/ShotCalculator` (a `SubsystemBase` that owns no motors; it uses `periodic()` only to publish) turns pose + alliance into distance to our hub, then a hood angle (`HOOD_TABLE` interpolation, clamped at the ends), plus an aim heading (`SHOOTER_FACING_DEG` offset). When `Shot/Tuning Mode` is on, the hood angle comes from `Shot/Hood Test deg` instead (nudged with the D-pad).
- `FieldConstants.LAYOUT` is the **single** AprilTag layout (currently `k2026RebuiltAndymark`) used by both Vision and ShotCalculator. The Limelight's field map must match it.

**Shooting.** `commands/VisionShootCommand` is one class for Vision Prep (no feed), Vision Shoot and Manual Shoot (fixed hood angle, aim always true). Suppliers for the hood angle and "aimed" are passed in. Feeding starts once the flywheel, hood and aim are all ready, then latches. In `RobotContainer`, the aim part is a separate drivetrain command (`FieldCentricFacingAngle` with the BlueAlliance perspective) run `alongWith` it.

**Autos.** There is one `SendableChooser` named `Auto Mode`, and it lists autos only, never bare paths:
- `PP Auto: <name>`: every `deploy/pathplanner/autos/*.auto` is added automatically. PathPlanner `NamedCommands` must be registered (`registerNamedCommands()`) **before** `buildAutoChooser()`. They are wrapped with `traced()`, which prints `[AUTO] start/end` and sets `Auto/<name> running`.
- `Choreo: <name>`: a method in `AutoRoutines` that must be registered by hand with `addChoreoRoutine(...)`. Trajectory names must match the `.traj` file names in `deploy/choreo/` (project file `Tests.chor`).
- Both libraries mirror paths for the Red alliance.

**Mechanisms.** All mechanisms use TalonFX on `CANBus.roboRIO()`, with CAN IDs hard-coded in each subsystem (Intake 41–43, Hood 45, Shooter 48–51 with followers). `RobotHealth` publishes battery, match time and per-motor current/temperature/connection status.

**Homing.** `commands/HardStopHomingCommand` is a reusable, encoder-less zeroing command for any TalonFX: seek slowly into the hard stop until a current spike (high current AND not moving), then stop pushing (coast) and let it settle; that relaxed point (touching, not pushing) = position 0, and the mechanism stays there. `Hood.homeCommand()` uses it; it runs on Back and automatically at every teleop start (`HOME_HOOD_ON_TELEOP` in `RobotContainer`). Dashboard: `Homing/<name>/State|Result|Amps|PeakAmps|VelocityRps|TravelRot|RelaxRot|Homed`.

**Generated code.** `generated/TunerConstants.java` comes from CTRE Tuner X. Regenerate it rather than hand-editing it, except for deliberate gain changes. `LimelightHelpers.java` is a vendored library file.

## Telemetry conventions

- Dashboard is Elastic; the layout is checked in as `elastic-layout.json`. Keys are grouped by prefix: `Localization/*`, `Shot/*`, `Auto/*`, plus the `Auto Field` Field2d (layers: Robot, Vision, Hub, PP Path, PP Target, Choreo Traj).
- For AdvantageScope, typed struct topics are published as well (`DriveState/Pose`, `Auto/PPPath`, `Auto/PPTarget`, `Auto/ChoreoTrajectory`, `Localization/VisionPose`, `Localization/SeenTags`, `Shot/Hub`). Field2d arrays are in degrees, so prefer the struct topics.
- `DataLogManager` records `.wpilog` files. Phoenix `HootAutoReplay` logs timestamps and joystick data.
