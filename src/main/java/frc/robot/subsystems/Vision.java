package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.StringJoiner;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.cscore.HttpCamera.HttpCameraKind;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.LimelightHelpers.RawFiducial;

/**
 * LOCALIZATION = "where is my robot on the field?"
 *
 * The drivetrain already guesses its pose from wheel encoders + gyro (odometry), but that guess
 * slowly drifts. Every loop, this class asks the Limelight "where do the AprilTags say the robot
 * is?" and, if the answer looks trustworthy, hands it to the drivetrain's pose estimator, which
 * blends it with odometry. The blended pose is what PathPlanner, Choreo, Elastic and
 * AdvantageScope all use.
 *
 * Where the tags are on the field comes from the field map (.fmap) uploaded to the Limelight,
 * so changing the fmap on the Limelight changes the answer automatically; no code change needed.
 */
public class Vision extends SubsystemBase {

    /* ======================= SETTINGS YOU MAY CHANGE ======================= */

    /** Limelight name = its hostname in the Limelight web page (yours shows "limelight-centre" in Elastic). */
    private static final String LIMELIGHT = "limelight-centre";

    /*
     * Where the camera lens is on the robot, measured from the CENTER of the robot on the FLOOR.
     * forward = toward the robot front (m), side = toward the robot's left (m), up = height (m),
     * roll/pitch/yaw in degrees (pitch > 0 = camera tilted UP, yaw > 0 = camera turned LEFT).
     * MEASURE THESE ON YOUR ROBOT. Wrong numbers = wrong pose.
     */
    private static final double CAM_FORWARD_M = 0.30;
    private static final double CAM_SIDE_M = 0.0;
    private static final double CAM_UP_M = 0.25;
    private static final double CAM_ROLL_DEG = 0.0;
    private static final double CAM_PITCH_DEG = 20.0;
    private static final double CAM_YAW_DEG = 0.0;

    /** Ignore tags farther than this (far tags = noisy pose). */
    private static final double MAX_TAG_DISTANCE_M = 4.0;
    /** Ignore MegaTag2 while spinning faster than this (heading lags = wrong pose). */
    private static final double MAX_SPIN_DEG_PER_SEC = 720.0;
    /** Ignore a lone tag whose ambiguity is above this (0 = sure, 1 = could be flipped). */
    private static final double MAX_SINGLE_TAG_AMBIGUITY = 0.7;
    /** How much we trust vision: std dev (m) for 1 tag at 1 m. Bigger = trust vision less. */
    private static final double XY_STD_DEV_AT_1M = 0.1;

    /** Official 2026 tag positions. ONLY used to draw the seen tags in AdvantageScope 3D. */
    private static final AprilTagFieldLayout FIELD_LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    /* ======================================================================= */

    private final CommandSwerveDrivetrain drivetrain;
    private final FieldObject2d visionGhost; // "Vision" robot drawn on the Field2d (Elastic)
    private double lastUsedTime = -1;        // when vision last corrected the pose (FPGA seconds)

    /* Typed poses for AdvantageScope (2D/3D field) */
    private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
    private final StructPublisher<Pose2d> visionPosePub =
        nt.getStructTopic("Localization/VisionPose", Pose2d.struct).publish();
    private final StructArrayPublisher<Pose3d> seenTagsPub =
        nt.getStructArrayTopic("Localization/SeenTags", Pose3d.struct).publish();

    public Vision(CommandSwerveDrivetrain drivetrain, FieldObject2d visionGhost) {
        this.drivetrain = drivetrain;
        this.visionGhost = visionGhost;

        // Tell the Limelight where it is mounted (overrides the value in its web page).
        LimelightHelpers.setCameraPose_RobotSpace(LIMELIGHT,
            CAM_FORWARD_M, CAM_SIDE_M, CAM_UP_M, CAM_ROLL_DEG, CAM_PITCH_DEG, CAM_YAW_DEG);

        // On/off switch on the dashboard (Elastic "Use Vision" toggle).
        SmartDashboard.putBoolean("Localization/Use Vision", true);

        // Show the Limelight video in Elastic (Camera Stream widget -> /CameraPublisher/limelight).
        if (RobotBase.isReal()) {
            int team = RobotController.getTeamNumber();   // e.g. 9609 -> static IP 10.96.9.11
            String staticIp = "10." + (team / 100) + "." + (team % 100) + ".11";
            CameraServer.addCamera(new HttpCamera(LIMELIGHT, new String[] {
                "http://" + staticIp + ":5800/stream.mjpg",
                "http://" + LIMELIGHT + ".local:5800/stream.mjpg"
            }, HttpCameraKind.kMJPGStreamer));
        }
    }

    @Override
    public void periodic() {
        var drive = drivetrain.getState();

        // STEP 1: give the Limelight our current heading. MegaTag2 needs it.
        LimelightHelpers.SetRobotOrientation(LIMELIGHT,
            drive.Pose.getRotation().getDegrees(),
            Math.toDegrees(drive.Speeds.omegaRadiansPerSecond), 0, 0, 0, 0);

        // STEP 2: ask the Limelight where the robot is.
        //   Disabled -> MegaTag1: works without a correct heading and ALSO fixes the heading,
        //               so the robot "finds itself" just by sitting in front of the tags.
        //   Enabled  -> MegaTag2: uses our gyro heading, much steadier while driving.
        boolean useMegaTag1 = DriverStation.isDisabled();
        PoseEstimate estimate = useMegaTag1
            ? LimelightHelpers.getBotPoseEstimate_wpiBlue(LIMELIGHT)
            : LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(LIMELIGHT);

        // STEP 3: decide if we trust it.
        String problem = findProblem(estimate, useMegaTag1, drive.Speeds.omegaRadiansPerSecond);
        boolean useVision = SmartDashboard.getBoolean("Localization/Use Vision", true);
        boolean accepted = problem == null && useVision;

        // STEP 4: if trusted, blend it into the drivetrain pose.
        double xyStdDev = 0;
        if (accepted) {
            // Farther tags -> less trust. More tags -> more trust.
            xyStdDev = Math.max(0.05,
                XY_STD_DEV_AT_1M * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount);
            // MegaTag1 may correct heading. MegaTag2's heading is just our gyro, so ignore it.
            double headingStdDev = useMegaTag1 ? xyStdDev : 9999999;
            drivetrain.addVisionMeasurement(estimate.pose, estimate.timestampSeconds,
                VecBuilder.fill(xyStdDev, xyStdDev, headingStdDev));
            lastUsedTime = Timer.getFPGATimestamp();
        }

        // STEP 5: show everything on the dashboards.
        String status = problem != null ? problem
            : !useVision ? "Vision OFF (dashboard toggle)"
            : "Using " + estimate.tagCount + " tag(s)";
        publish(estimate, useMegaTag1, accepted, status, xyStdDev);
    }

    /** Seconds since vision last corrected the pose (999 = never). Big number = pose is odometry-only. */
    public double getSecondsSinceVisionUsed() {
        return lastUsedTime < 0 ? 999 : Timer.getFPGATimestamp() - lastUsedTime;
    }

    /** Returns why the estimate should be ignored, or null if it looks good. */
    private String findProblem(PoseEstimate est, boolean megaTag1, double omegaRadPerSec) {
        if (est == null) return "No Limelight data (camera off / wrong name?)";
        if (est.tagCount == 0) return "No tags seen";
        if (est.avgTagDist > MAX_TAG_DISTANCE_M) return "Tags too far";
        if (!megaTag1 && Math.abs(Math.toDegrees(omegaRadPerSec)) > MAX_SPIN_DEG_PER_SEC) {
            return "Spinning too fast";
        }
        if (megaTag1 && est.tagCount == 1 && est.rawFiducials.length == 1 && est.rawFiducials[0] != null
                && est.rawFiducials[0].ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
            return "Single tag too ambiguous";
        }
        if (!isOnField(est.pose)) return "Pose outside field";
        return null;
    }

    private static boolean isOnField(Pose2d pose) {
        return pose.getX() >= 0 && pose.getX() <= FIELD_LAYOUT.getFieldLength()
            && pose.getY() >= 0 && pose.getY() <= FIELD_LAYOUT.getFieldWidth();
    }

    private void publish(PoseEstimate est, boolean megaTag1, boolean accepted, String status, double xyStdDev) {
        Pose2d robot = drivetrain.getState().Pose;
        boolean seesTags = est != null && est.tagCount > 0;

        // Numbers for Elastic (all under SmartDashboard/Localization)
        SmartDashboard.putString("Localization/Status", status);
        SmartDashboard.putBoolean("Localization/Sees Tags", seesTags);
        SmartDashboard.putBoolean("Localization/Vision Used", accepted);
        SmartDashboard.putString("Localization/Mode", megaTag1 ? "MegaTag1 (disabled)" : "MegaTag2 (enabled)");
        SmartDashboard.putNumber("Localization/Robot X m", round(robot.getX()));
        SmartDashboard.putNumber("Localization/Robot Y m", round(robot.getY()));
        SmartDashboard.putNumber("Localization/Robot Heading deg", round(robot.getRotation().getDegrees()));
        SmartDashboard.putNumber("Localization/Tag Count", seesTags ? est.tagCount : 0);
        SmartDashboard.putString("Localization/Tag IDs", seesTags ? tagIds(est) : "-");
        SmartDashboard.putNumber("Localization/Vision X m", seesTags ? round(est.pose.getX()) : 0);
        SmartDashboard.putNumber("Localization/Vision Y m", seesTags ? round(est.pose.getY()) : 0);
        SmartDashboard.putNumber("Localization/Vision Heading deg", seesTags ? round(est.pose.getRotation().getDegrees()) : 0);
        SmartDashboard.putNumber("Localization/Avg Tag Distance m", seesTags ? round(est.avgTagDist) : 0);
        SmartDashboard.putNumber("Localization/Latency ms", est != null ? round(est.latency) : 0);
        SmartDashboard.putNumber("Localization/XY Std Dev m", round(xyStdDev));

        // Poses for the field views
        if (seesTags) {
            visionGhost.setPose(est.pose);
            visionPosePub.set(est.pose);
            seenTagsPub.set(seenTagPoses(est));
        } else {
            visionGhost.setPoses(); // hide the ghost
            seenTagsPub.set(new Pose3d[0]);
        }
    }

    private static String tagIds(PoseEstimate est) {
        StringJoiner ids = new StringJoiner(", ");
        for (RawFiducial tag : est.rawFiducials) {
            if (tag != null) ids.add(String.valueOf(tag.id));
        }
        return ids.toString();
    }

    private static Pose3d[] seenTagPoses(PoseEstimate est) {
        List<Pose3d> poses = new ArrayList<>();
        for (RawFiducial tag : est.rawFiducials) {
            if (tag != null) FIELD_LAYOUT.getTagPose(tag.id).ifPresent(poses::add);
        }
        return poses.toArray(new Pose3d[0]);
    }

    private static double round(double value) {
        return Math.round(value * 100.0) / 100.0;
    }
}
