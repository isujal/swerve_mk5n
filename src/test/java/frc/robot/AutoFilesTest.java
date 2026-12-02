package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.io.File;

import org.junit.jupiter.api.Test;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.wpilibj.Filesystem;

/** Makes sure every PathPlanner path and Choreo trajectory in deploy/ can be loaded. */
class AutoFilesTest {
    @Test
    void pathPlannerPathsLoad() throws Exception {
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/paths");
        File[] files = dir.listFiles((d, n) -> n.endsWith(".path"));
        assertNotNull(files);
        assertTrue(files.length > 0);
        for (File f : files) {
            String name = f.getName().replace(".path", "");
            PathPlannerPath path = PathPlannerPath.fromPathFile(name);
            assertFalse(path.getAllPathPoints().isEmpty(), name);
        }
    }

    @Test
    void choreoTrajectoriesLoad() {
        File dir = new File(Filesystem.getDeployDirectory(), "choreo");
        File[] files = dir.listFiles((d, n) -> n.endsWith(".traj"));
        assertNotNull(files);
        assertTrue(files.length > 0);
        for (File f : files) {
            String name = f.getName().replace(".traj", "");
            var traj = Choreo.<SwerveSample>loadTrajectory(name);
            assertTrue(traj.isPresent(), name);
            assertFalse(traj.get().samples().isEmpty(), name);
        }
    }

    @Test
    void lPathEndsAtCorner() {
        var traj = Choreo.<SwerveSample>loadTrajectory("LPath").orElseThrow();
        var end = traj.getFinalPose(false).orElseThrow();
        assertEquals(5.0, end.getX(), 1e-6);
        assertEquals(4.0, end.getY(), 1e-6);
    }
}
