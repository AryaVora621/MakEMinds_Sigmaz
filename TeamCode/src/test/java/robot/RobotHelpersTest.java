package robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import com.pedropathing.geometry.Pose;

import org.junit.After;
import org.junit.Test;

/** Hardware-free helpers of {@link Robot}: acceleration filter and the auto -> teleop saved pose. */
public class RobotHelpersTest {
    @org.junit.Test
    public void targetCellFollowsTheSideOfTheFieldWithABandInTheMiddle() {
        org.junit.Assert.assertTrue(Robot.farSide(120, false, 2));
        org.junit.Assert.assertFalse(Robot.farSide(20, true, 2));
        org.junit.Assert.assertTrue(Robot.farSide(73, true, 2));
        org.junit.Assert.assertFalse(Robot.farSide(73, false, 2));
        org.junit.Assert.assertTrue(Robot.farSide(Double.NaN, true, 2));
    }
    @After
    public void clear() {
        Robot.takeSavedPose();
    }

    @Test
    public void accelFilterSmoothsFiniteSamples() {
        assertEquals(2.5, Robot.filterAccel(0, 3, 4, 0.5), 1e-12);   // |(3,4)| = 5, half way from 0
        assertEquals(5, Robot.filterAccel(5, 3, 4, 0.25), 1e-12);
    }

    @Test
    public void nonFiniteSampleDoesNotLatchTheFilter() {
        // A single NaN / infinite follower acceleration used to make the filter NaN forever (readyToFire never true).
        assertEquals(7, Robot.filterAccel(7, Double.NaN, 0, 0.25), 0);
        assertEquals(7, Robot.filterAccel(7, Double.POSITIVE_INFINITY, 0, 0.25), 0);
        double f = Robot.filterAccel(Double.NaN, 3, 4, 0.25);
        assertEquals(5, f, 0);                                          // recovers from a poisoned previous value
        assertEquals(0, Robot.filterAccel(Double.NaN, Double.NaN, 1, 0.25), 0);
    }

    @Test
    public void savedPoseIsUsedOnceAndRejectsNonFinite() {
        Pose p = new Pose(10, 20, 1);
        Robot.setSavedPoseForTest(p);
        assertSame(p, Robot.takeSavedPose());
        assertNull("saved pose must be consumed", Robot.takeSavedPose());

        Robot.setSavedPoseForTest(new Pose(Double.NaN, 20, 1));
        assertNull(Robot.takeSavedPose());
        Robot.setSavedPoseForTest(new Pose(10, 20, Double.POSITIVE_INFINITY));
        assertNull(Robot.takeSavedPose());
        Robot.setSavedPoseForTest(null);
        assertNull(Robot.takeSavedPose());
    }

    @Test
    public void returnedPoseIsAvailableOnceMore() {
        // TeleOp stopped during INIT: the pose it took is put back for the next TeleOp.
        Pose p = new Pose(10, 20, 1);
        Robot.setSavedPoseForTest(p);
        Pose carried = Robot.takeSavedPose();
        Robot.restoreSavedPose(carried);
        assertSame(p, Robot.takeSavedPose());
        assertNull("restored pose must still be used only once", Robot.takeSavedPose());
    }

    @Test
    public void restoringAFallbackStartSavesNothing() {
        Robot.restoreSavedPose(null);   // started from the fallback pose: nothing to give back
        assertNull(Robot.takeSavedPose());
    }
}
