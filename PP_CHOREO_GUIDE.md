# PathPlanner + Choreo Guide

This project can run autos from **PathPlanner** and from **Choreo**. Both appear in one dashboard chooser called **`Auto Mode`**.

## What's where

| Thing | File |
|---|---|
| PathPlanner setup (`AutoBuilder.configure`) | `src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java` → `configureAutoBuilder()` |
| Choreo setup (`AutoFactory` + `followPath`) | same file → `createAutoFactory()` / `followPath()` |
| Choreo auto routines | `src/main/java/frc/robot/AutoRoutines.java` |
| Chooser + field visualization | `src/main/java/frc/robot/RobotContainer.java` |
| PathPlanner GUI project | `src/main/deploy/pathplanner/` (`paths/*.path`, `autos/*.auto`, `settings.json`) |
| Choreo GUI project | `src/main/deploy/choreo/Tests.chor` + `*.traj` |
| Vendor libraries | `vendordeps/PathplannerLib.json`, `vendordeps/ChoreoLib2026.json` |
| Test that every path file loads | `src/test/java/frc/robot/AutoFilesTest.java` (runs on `./gradlew build`) |

### What's in the `Auto Mode` chooser (autos only)

The chooser lists **only autos, meaning things you'd actually run on the robot**. Bare paths and trajectories are never listed.

| Chooser entry | Comes from | How it gets there |
|---|---|---|
| `Do Nothing` (default) | — | always there (safe default) |
| `PP Auto: <name>` | `pathplanner/autos/<name>.auto` | **automatic**: every PathPlanner auto is added at startup |
| `Choreo: <name>` | a routine method in `AutoRoutines.java` | **you register it** in `RobotContainer.buildAutoChooser()` |

Right now you'll see: `PP Auto: LPath`, `PP Auto: Tests`, `Choreo: LPath Auto`, `Choreo: SimplePath Auto`.

- **PathPlanner:** a `.path` file does nothing on its own. To run it, put it in an auto. In the GUI, go to **Autos → +** and drag the path in, then save and deploy. The auto appears as `PP Auto: <name>`.
- **Choreo:** Choreo has no auto files, so an auto is a routine in code. See *Adding another Choreo auto* below.
- If a PathPlanner auto fails to load, it's skipped with a warning instead of crashing the robot.
- At startup the console prints `[Auto] Chooser loaded N PathPlanner autos, N Choreo routines`.

**In Elastic:** add the `SmartDashboard/Auto Mode` widget and display it as a **ComboBox Chooser**.

Each L path goes from **(3, 6) → (5, 6) → (5, 4)** (meters, blue-origin field coordinates). The robot drives 2 m forward, stops, then drives 2 m to its right. Its heading stays at 0°.

On the **Red** alliance both libraries mirror the paths automatically.

---

## 1. Run it in simulation

1. Open the project in WPILib VS Code.
2. Press `Ctrl+Shift+P`, choose **WPILib: Simulate Robot Code**, and pick **Sim GUI** when asked.
3. In the Sim GUI:
   - **NetworkTables → SmartDashboard → Auto Mode**: pick an auto (for example `Choreo: LPath`).
   - **Robot State** panel: click **Autonomous**.
4. To see the robot, open **NetworkTables → SmartDashboard → Auto Field** (it opens a Field2d window).

From a terminal you can run `./gradlew simulateJava` instead.

## 2. Visualize it

The code publishes a Field2d at **`SmartDashboard/Auto Field`** with these layers:

| Object | Meaning |
|---|---|
| `Robot` | where the robot thinks it is (odometry) |
| `PP Path` | the PathPlanner path being followed right now |
| `PP Target` | the pose PathPlanner is trying to reach at this instant |
| `Choreo Traj` | the Choreo trajectory being followed (cleared when it finishes) |

You can view it in any of these:

- **Sim GUI / Glass**: open `SmartDashboard → Auto Field`. Right-click the field to pick the year's field image.
- **AdvantageScope** (recommended; it ships with WPILib). Use the **struct** topics. They are typed `Pose2d` values, so AdvantageScope always reads the rotation correctly.
  1. Connect with **File → Connect to Simulator** (or **Connect to Robot** on a real robot).
  2. Add a **2D Field** or **3D Field** tab.
  3. Drag in `DriveState/Pose` as the **Robot**.
  4. Drag in `Auto/ChoreoTrajectory` or `Auto/PPPath` as a **Trajectory**.
  5. Drag in `Auto/ChoreoTarget` or `Auto/PPTarget` as a **Ghost**. This is where the follower wants the robot to be right now.
  6. To check heading tracking, add a **Line Graph** tab and plot `DriveState/Pose` → rotation against `Auto/ChoreoTarget` (or `Auto/PPTarget`) → rotation.
  7. You can also drag `DriveState/ModuleStates` into a **Swerve** tab.
  - Don't use `Pose/Robot` or `SmartDashboard/Auto Field/Robot` here. Those are Field2d number arrays with the angle in **degrees**. If they get read as radians, the robot looks like it spins randomly.
- **Elastic / Shuffleboard**: add the `Auto Field` Field2d widget and the `Auto Mode` chooser.

To compare the planned path with what the robot really drove, record a match. Then open the `.wpilog` file (or the `.hoot` file through CTRE's tools) in AdvantageScope.

---

## 3. Make an L path in Choreo (step by step)

The repo already contains `choreo/LPath.traj`, so the code runs right away. Its samples were generated with a simple trapezoidal motion profile (2 m/s, 3 m/s²), not by Choreo's optimizer. **Open it in Choreo and press Generate** once to get a properly optimized version. You can also build your own L path from scratch:

1. **Install Choreo**: download it from <https://choreo.autos> (or the SleipnirGroup/Choreo GitHub releases). Use a 2026 version to match `ChoreoLib2026.json`.
2. **Open the project**: **File → Open Project** → `src/main/deploy/choreo/Tests.chor`.
   - All trajectories are saved next to this file. **Always open this exact `.chor`.** Never make a new one somewhere else, or the robot won't find your paths.
3. **Check the robot config** (gear icon / **Robot Config**): mass 135 lb, MOI, wheel radius, gearing, motor max speed and torque, bumper size, and module positions (10.5 in). These values came with the example project, so match them to your real robot. Bad numbers give bad paths.
4. **Create the trajectory**: click **+** next to *Paths/Trajectories*. Rename it to `LPath`. **The name must match** `routine.trajectory("LPath")` in `AutoRoutines.java`.
5. **Place 3 waypoints** (choose the *Pose waypoint* tool, click the field, then type exact values in the sidebar):

   | # | X (m) | Y (m) | Heading |
   |---|---|---|---|
   | 0 (start) | 3.0 | 6.0 | 0° |
   | 1 (corner) | 5.0 | 6.0 | 0° |
   | 2 (end) | 5.0 | 4.0 | 0° |

6. **Make the corner sharp**: add a **Stop Point** constraint on waypoint **1**. Without it, Choreo cuts the corner into a curve.
   - The start and end already have stop points by default.
   - Optional: add a **Max Velocity** constraint (for example 2 m/s) over the whole path while testing.
7. Click **Generate**. Choreo solves for the time-optimal path and writes `LPath.traj`.
8. **Save** with `Ctrl+S`.
9. **Deploy** with `./gradlew deploy` (or **WPILib: Deploy Robot Code**). Anything under `src/main/deploy/` is copied to the roboRIO.
10. In Elastic's `Auto Mode` dropdown, pick **`Choreo: LPath Auto`** and enable Autonomous. It's already registered in `AutoRoutines.lPathAuto()`. A *new* trajectory needs a routine; see *Adding another Choreo auto* below.

### Adding another Choreo auto

1. Make the trajectory in Choreo (say `MyPath`), press **Generate**, and save.
2. Add a routine in `AutoRoutines.java`:

   ```java
   public AutoRoutine myPathAuto() {
       return followTrajectory("MyPath");   // reset odometry + follow
   }
   ```

3. Register it in `RobotContainer.buildAutoChooser()`:

   ```java
   addChoreoRoutine("Choreo: MyPath Auto", choreoRoutines::myPathAuto);
   ```

4. Deploy. It now appears in Elastic.

For multi-step autos, see the commented `lThenSimple()` example in `AutoRoutines.java`.

Inside a routine:

```java
var a = routine.trajectory("A");
var b = routine.trajectory("B");
routine.active().onTrue(a.resetOdometry().andThen(a.cmd()));
a.done().onTrue(b.cmd());                       // start B when A ends
a.atTime("intake").onTrue(intake.runCmd());     // "intake" = event marker set in Choreo
```

You can also split one trajectory at a waypoint (mark it **Split** in Choreo) and use `routine.trajectory("LPath", 0)`, `("LPath", 1)` and so on.

## 4. Make or change a PathPlanner path

1. Open **PathPlanner** and choose **Open Robot Project** → the repo root folder.
2. Edit `LPath` under **Paths**. For a sharper corner, drag the corner waypoint's control handles closer to the waypoint. The *Slow Corner* constraint zone slows the robot near the corner.
3. Autos live under **Autos**. Every `.auto` file appears as `PP Auto: <name>` automatically. A path only runs when it's inside an auto.
4. PathPlanner robot settings (**Settings** tab) live in `pathplanner/settings.json`. Keep them consistent with Choreo's robot config.

> PathPlanner can also follow a Choreo trajectory: `AutoBuilder.followPath(PathPlannerPath.fromChoreoTrajectory("LPath"))`, or check *Choreo paths* in a PathPlanner auto. The setup above keeps the two libraries separate on purpose, so it's clear which one is driving.

## 5. Tuning

- Both followers use the same feedback gains: translation **P = 10**, rotation **P = 7**.
  - PathPlanner: `PPHolonomicDriveController` in `configureAutoBuilder()`.
  - Choreo: `m_pathXController` / `m_pathYController` / `m_pathThetaController`.
- If the robot overshoots or oscillates on carpet, lower P. If it lags behind the path, raise it.
- First make sure teleop odometry is accurate (wheel radius and gyro). Paths can only be as good as odometry.

## Troubleshooting

| Problem | Fix |
|---|---|
| New path doesn't show in Elastic | That's expected: only autos are listed. For PathPlanner, put the path in an `.auto`. For Choreo, add and register a routine. Then redeploy. |
| Choreo routine does nothing / "trajectory not found" | The trajectory name in Choreo ≠ the string in `routine.trajectory(...)`, or you didn't deploy after saving. |
| Robot starts in the wrong place | Both autos reset odometry to the path's start pose. Physically place the robot there before enabling. |
| Robot heading in AdvantageScope looks random / jumpy | (1) You dragged a Field2d number array (`Pose/Robot`, `Auto Field/Robot`), which is in degrees. Use the `DriveState/Pose` struct instead. (2) `SimplePath` / `Tests` *intentionally* spin to 90° and back in about 1 s. Use `LPath` for a constant heading. (3) On Red, the heading is 180°, and a line graph flips between +180 and −180. That's the same angle, not a jump. |
| Path mirrored unexpectedly | Check the alliance color in the Driver Station / Sim GUI. Red flips paths. |
| `./gradlew build` fails in `AutoFilesTest` | A `.path` or `.traj` file is broken or empty. Re-save or regenerate it in the GUI. |
