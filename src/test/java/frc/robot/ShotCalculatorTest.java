package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

import frc.robot.shooting.ShotCalculator;

/** Checks the shooting math without a robot. Runs with ./gradlew build. */
class ShotCalculatorTest {

    @Test
    void hubCentersMatchTheFieldMap() {
        // Hub centers on both 2026 field versions are within ~2 cm of these (AndyMark: 4.612/4.021)
        assertEquals(4.62, ShotCalculator.BLUE_HUB.getX(), 0.03);
        assertEquals(4.03, ShotCalculator.BLUE_HUB.getY(), 0.03);
        assertEquals(11.91, ShotCalculator.RED_HUB.getX(), 0.03);
        assertEquals(4.03, ShotCalculator.RED_HUB.getY(), 0.03);
        // The two hubs are mirror images about the field center
        double fieldLength = frc.robot.FieldConstants.LAYOUT.getFieldLength();
        assertEquals(fieldLength, ShotCalculator.BLUE_HUB.getX() + ShotCalculator.RED_HUB.getX(), 0.01);
    }

    @Test
    void distanceAndAimToBlueHub() {
        // 2 m straight in front of the blue hub (on the blue driver-station side)
        Pose2d robot = new Pose2d(ShotCalculator.BLUE_HUB.getX() - 2.0, ShotCalculator.BLUE_HUB.getY(), Rotation2d.kZero);
        assertEquals(2.0, ShotCalculator.distanceToHub(robot, ShotCalculator.BLUE_HUB), 1e-9);
        // hub is straight ahead (+X), so the robot should face 0 deg (minus the shooter offset)
        assertEquals(-ShotCalculator.SHOOTER_FACING_DEG,
            ShotCalculator.aimHeading(robot, ShotCalculator.BLUE_HUB).getDegrees(), 1e-9);
    }

    @Test
    void hoodTableInterpolatesAndClamps() {
        double[][] t = ShotCalculator.HOOD_TABLE;
        // exactly on a point
        assertEquals(t[1][1], ShotCalculator.hoodAngleFor(t[1][0]), 1e-9);
        // halfway between two points -> halfway between the angles
        double midDist = (t[1][0] + t[2][0]) / 2.0;
        assertEquals((t[1][1] + t[2][1]) / 2.0, ShotCalculator.hoodAngleFor(midDist), 1e-9);
        // outside the table -> end values
        assertEquals(t[0][1], ShotCalculator.hoodAngleFor(0.1), 1e-9);
        assertEquals(t[t.length - 1][1], ShotCalculator.hoodAngleFor(20.0), 1e-9);
    }
}
