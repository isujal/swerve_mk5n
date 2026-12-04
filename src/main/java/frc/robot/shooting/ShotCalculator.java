package frc.robot.shooting;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.FieldConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

/**
 * SHOT CALCULATOR: turns the robot pose (from vision + odometry) into shooting numbers.
 *
 *   robot pose ──► distance to OUR hub ──► HOOD_MAP (interpolation) ──► hood angle
 *              └─► direction to our hub ──► heading the robot must face (aim)
 *
 * It owns no motors. Commands ask it "what hood angle?" and "am I aimed?".
 * It extends SubsystemBase only so periodic() runs and publishes the numbers to Elastic.
 */
public class ShotCalculator extends SubsystemBase {

    /* ======================= SETTINGS YOU MAY CHANGE ======================= */

    /**
     * HOOD TABLE: distance to hub center (m) -> hood angle (deg).
     * Between two points the angle is a straight line (linear interpolation).
     * Below the first / above the last point it stays at the end value (clamped).
     *
     * THESE NUMBERS ARE NOT TUNED YET. Fill them in with Tuning Mode (see the explanation in chat):
     * stand at each distance, find the hood angle that scores, write it here.
     */
    public static final double[][] HOOD_TABLE = {
        // distance m, hood deg
        { 1.9, 4.5 },
        { 2.17, 12.0 },
        { 2.4, 16.0 },
        { 2.7, 20.0 },
        { 3.0, 24.0 },
        { 3.2, 28.0 },
    };

    /** Flywheel speed for every shot (no RPM table yet). 1500 = your current ShootSeq value. */
    public static final double SHOOTER_RPM = 1500.0;

    /**
     * Which side of the robot the shooter points out of, relative to the robot FRONT.
     * 0 = shooter faces forward, 180 = shooter faces backward.
     */
    public static final double SHOOTER_FACING_DEG = 0.0;

    /** Robot heading must be within this many degrees of the hub direction to shoot. */
    public static final double AIM_TOLERANCE_DEG = 3.0;

    /** Flywheel must be within this many RPM of the target to shoot. */
    public static final double RPM_TOLERANCE = 100.0;

    /** Hub AprilTag IDs (2026 field). The hub center is the middle of these tags. */
    private static final int[] BLUE_HUB_TAG_IDS = {18, 19, 20, 21, 24, 25, 26, 27};
    private static final int[] RED_HUB_TAG_IDS  = {2, 3, 4, 5, 8, 9, 10, 11};

    /* ======================================================================= */

    /** Field version is chosen in FieldConstants (AndyMark / Welded). */
    private static final AprilTagFieldLayout FIELD = FieldConstants.LAYOUT;

    /** Hub centers in field coordinates (blue origin). AndyMark: blue ≈ (4.61, 4.02), red ≈ (11.90, 4.02). */
    public static final Translation2d BLUE_HUB = centerOfTags(BLUE_HUB_TAG_IDS);
    public static final Translation2d RED_HUB  = centerOfTags(RED_HUB_TAG_IDS);

    public static final InterpolatingDoubleTreeMap HOOD_MAP = new InterpolatingDoubleTreeMap();
    static {
        for (double[] point : HOOD_TABLE) {
            HOOD_MAP.put(point[0], point[1]);
        }
    }

    /* Dashboard keys for tuning */
    private static final String TUNING_MODE_KEY = "Shot/Tuning Mode";
    private static final String TEST_HOOD_KEY = "Shot/Hood Test deg";

    private final CommandSwerveDrivetrain drivetrain;
    private final Vision vision;
    private final FieldObject2d hubMarker;
    private final StructPublisher<Pose2d> hubPub =
        NetworkTableInstance.getDefault().getStructTopic("Shot/Hub", Pose2d.struct).publish();

    public ShotCalculator(CommandSwerveDrivetrain drivetrain, Vision vision, FieldObject2d hubMarker) {
        this.drivetrain = drivetrain;
        this.vision = vision;
        this.hubMarker = hubMarker;
        SmartDashboard.putBoolean(TUNING_MODE_KEY, false);
        SmartDashboard.putNumber(TEST_HOOD_KEY, 20.0);
        SmartDashboard.putBoolean("Shot/Ready", false);   // updated by VisionShootCommand
        SmartDashboard.putBoolean("Shot/Feeding", false);
    }

    /* ---------------- pure math (also used by the unit test) ---------------- */

    /** Distance from the robot center to the hub center, meters. */
    public static double distanceToHub(Pose2d robot, Translation2d hub) {
        return robot.getTranslation().getDistance(hub);
    }

    /** The field heading the ROBOT must face so the SHOOTER points at the hub. */
    public static Rotation2d aimHeading(Pose2d robot, Translation2d hub) {
        Rotation2d robotToHub = hub.minus(robot.getTranslation()).getAngle();
        return robotToHub.minus(Rotation2d.fromDegrees(SHOOTER_FACING_DEG));
    }

    /** Hood angle for a distance, from the table. */
    public static double hoodAngleFor(double distanceM) {
        return HOOD_MAP.get(distanceM);
    }

    /* ---------------- live values (use the current pose + alliance) ---------------- */

    /** OUR hub: the red hub when we are red, otherwise blue. */
    public Translation2d getHub() {
        boolean red = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
        return red ? RED_HUB : BLUE_HUB;
    }

    public Pose2d getRobotPose() {
        return drivetrain.getState().Pose;
    }

    public double getDistance() {
        return distanceToHub(getRobotPose(), getHub());
    }

    public Rotation2d getAimHeading() {
        return aimHeading(getRobotPose(), getHub());
    }

    /** How far (deg) the robot heading is from the aim heading. 0 = perfectly aimed. */
    public double getAimErrorDeg() {
        return getAimHeading().minus(getRobotPose().getRotation()).getDegrees();
    }

    public boolean isAimed() {
        return Math.abs(getAimErrorDeg()) < AIM_TOLERANCE_DEG;
    }

    public boolean isTuningMode() {
        return SmartDashboard.getBoolean(TUNING_MODE_KEY, false);
    }

    /**
     * The hood angle to use RIGHT NOW.
     * Tuning Mode ON  -> the number you type in "Shot/Hood Test deg" (to find good values).
     * Tuning Mode OFF -> the table value for the current distance (normal driving).
     */
    public double getHoodTargetDeg() {
        if (isTuningMode()) {
            return SmartDashboard.getNumber(TEST_HOOD_KEY, 20.0);
        }
        return hoodAngleFor(getDistance());
    }

    /** Change the test hood angle by a few degrees (bound to the D-pad). */
    public void nudgeTestHood(double deltaDeg) {
        SmartDashboard.putNumber(TEST_HOOD_KEY, SmartDashboard.getNumber(TEST_HOOD_KEY, 20.0) + deltaDeg);
    }

    /** True if the distance is inside the tuned table (outside = clamped, probably misses). */
    public boolean isInRange() {
        double d = getDistance();
        return d >= HOOD_TABLE[0][0] && d <= HOOD_TABLE[HOOD_TABLE.length - 1][0];
    }

    @Override
    public void periodic() {
        Translation2d hub = getHub();
        hubMarker.setPose(new Pose2d(hub, Rotation2d.kZero));
        hubPub.set(new Pose2d(hub, Rotation2d.kZero));

        SmartDashboard.putNumber("Shot/Distance m", round(getDistance()));
        SmartDashboard.putNumber("Shot/Hood Target deg", round(getHoodTargetDeg()));
        SmartDashboard.putNumber("Shot/Aim Heading deg", round(getAimHeading().getDegrees()));
        SmartDashboard.putNumber("Shot/Aim Error deg", round(getAimErrorDeg()));
        SmartDashboard.putBoolean("Shot/Aimed", isAimed());
        SmartDashboard.putBoolean("Shot/In Range", isInRange());
        SmartDashboard.putNumber("Shot/Seconds Since Vision", round(vision.getSecondsSinceVisionUsed()));
    }

    private static Translation2d centerOfTags(int[] ids) {
        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (int id : ids) {
            var pose = FIELD.getTagPose(id).orElseThrow();
            minX = Math.min(minX, pose.getX());
            maxX = Math.max(maxX, pose.getX());
            minY = Math.min(minY, pose.getY());
            maxY = Math.max(maxY, pose.getY());
        }
        return new Translation2d((minX + maxX) / 2.0, (minY + maxY) / 2.0);
    }

    private static double round(double value) {
        return Math.round(value * 100.0) / 100.0;
    }
}
