package commands.subsystems.grouped_subsystems.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import commands.field.Alliance;
import commands.field.FieldConstants;
import commands.subsystems.flywheel.FlywheelTunables;

/** Aiming for a shooter fixed to the chassis: the solution is a heading for the robot plus a flywheel RPM. */
public class ShotAimingTest {
    private ShotAiming.ShotSource savedSource;
    private boolean savedLatency, savedMove;
    private double[] savedDist, savedRpm;
    private double savedMinRpm, savedMaxRpm;

    @Before
    public void save() {
        savedSource = ShooterTunables.SHOT_SOURCE;
        savedLatency = ShooterTunables.USE_LATENCY_COMPENSATION;
        savedMove = ShooterTunables.USE_SHOOT_ON_THE_MOVE;
        savedDist = ShooterTunables.TABLE_DISTANCE_IN;
        savedRpm = ShooterTunables.TABLE_RPM;
        savedMinRpm = FlywheelTunables.MIN_RPM;
        savedMaxRpm = ShooterTunables.MAX_RPM;
        ShooterTunables.TABLE_DISTANCE_IN = new double[]{36, 108};
        ShooterTunables.TABLE_RPM = new double[]{2800, 3800};
    }

    @After
    public void restore() {
        ShooterTunables.SHOT_SOURCE = savedSource;
        ShooterTunables.USE_LATENCY_COMPENSATION = savedLatency;
        ShooterTunables.USE_SHOOT_ON_THE_MOVE = savedMove;
        ShooterTunables.TABLE_DISTANCE_IN = savedDist;
        ShooterTunables.TABLE_RPM = savedRpm;
        FlywheelTunables.MIN_RPM = savedMinRpm;
        ShooterTunables.MAX_RPM = savedMaxRpm;
    }

    private static double bearingDeg(double x, double y, Alliance a, boolean farUp) {
        return Math.toDegrees(Math.atan2(FieldConstants.aimY(farUp) - y, FieldConstants.aimX(a) - x));
    }

    @Test
    public void tableModeAimsTheChassisAtTheRaisedCell() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        ShotAiming.Solution s = ShotAiming.solve(20, 20, 0, 0, 0, 0, Alliance.RED, false);
        assertTrue(s.ok);
        double bearing = bearingDeg(20, 20, Alliance.RED, false);
        assertEquals(bearing, Math.toDegrees(s.aimHeadingRad), 1e-9);
        assertEquals("facing +x, the target is up and to the left: turn counter-clockwise", bearing, s.aimErrorDeg, 1e-9);
        assertTrue(s.aimErrorDeg > 0);
        double d = Math.hypot(FieldConstants.aimX(Alliance.RED) - 20, FieldConstants.aimY(false) - 20);
        assertEquals(d, s.distanceIn, 1e-9);
        assertEquals(ShotTable.rpm(d), s.rpm, 1e-9);
        assertTrue(s.reachable);
    }

    @Test
    public void aimErrorIsZeroWhenFacingTheTargetAndWrapsTheShortWay() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        double bearing = Math.toRadians(bearingDeg(20, 20, Alliance.RED, false));
        assertEquals(0, ShotAiming.solve(20, 20, bearing, 0, 0, 0, Alliance.RED, false).aimErrorDeg, 1e-9);
        // Facing 170 deg the other way round must ask for the short turn, never more than 180.
        ShotAiming.Solution s = ShotAiming.solve(20, 20, bearing + Math.toRadians(190), 0, 0, 0, Alliance.RED, false);
        assertEquals(170, s.aimErrorDeg, 1e-6);
    }

    @Test
    public void targetFollowsTheAllianceAndTheTipState() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        double red = ShotAiming.solve(72, 20, 0, 0, 0, 0, Alliance.RED, false).aimHeadingRad;
        double blue = ShotAiming.solve(72, 20, 0, 0, 0, 0, Alliance.BLUE, false).aimHeadingRad;
        assertTrue("red hive is on the low-x side", Math.cos(red) < 0);
        assertTrue("blue hive is on the high-x side", Math.cos(blue) > 0);
        double audience = ShotAiming.solve(20, 72, 0, 0, 0, 0, Alliance.RED, false).aimHeadingRad;
        double far = ShotAiming.solve(20, 72, 0, 0, 0, 0, Alliance.RED, true).aimHeadingRad;
        assertTrue("audience cell is below the pivot", Math.sin(audience) < 0);
        assertTrue("far cell is above the pivot", Math.sin(far) > 0);
    }

    @Test
    public void rpmOutsideTheFlywheelRangeIsUnreachable() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        ShooterTunables.TABLE_RPM = new double[]{1000, 1000};
        ShotAiming.Solution low = ShotAiming.solve(20, 20, 0, 0, 0, 0, Alliance.RED, false);
        assertTrue(low.ok);
        assertFalse("below MIN_RPM the flywheel would overshoot the shot", low.reachable);

        ShooterTunables.TABLE_RPM = new double[]{9000, 9000};
        ShotAiming.Solution high = ShotAiming.solve(20, 20, 0, 0, 0, 0, Alliance.RED, false);
        assertFalse(high.reachable);
        assertTrue(high.reason, high.reason.contains("MAX_RPM"));
    }

    @Test
    public void latencyCompensationLeadsThePose() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        ShooterTunables.USE_LATENCY_COMPENSATION = false;
        double still = ShotAiming.solve(20, 20, 0, 0, 0, 0, Alliance.RED, false).distanceIn;
        double movingNoComp = ShotAiming.solve(20, 20, 0, 60, 0, 0, Alliance.RED, false).distanceIn;
        assertEquals(still, movingNoComp, 1e-12);
        ShooterTunables.USE_LATENCY_COMPENSATION = true;
        double movingComp = ShotAiming.solve(20, 20, 0, 60, 0, 0, Alliance.RED, false).distanceIn;
        assertTrue("driving toward the hive shortens the solved distance", movingComp < still);
    }

    @Test
    public void physicsModeScoresFromTheOpenSideAndRefusesFromBehind() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.PHYSICS;
        // Audience cell up: its opening faces the audience (low y). A far shot from the audience side works...
        ShotAiming.Solution front = ShotAiming.solve(138, 2, 0, 0, 0, 0, Alliance.RED, false);
        assertTrue(front.statusText(), front.ok);
        assertFalse(front.statusText(), front.fromBehind);
        assertEquals(bearingDeg(138, 2, Alliance.RED, false), Math.toDegrees(front.aimHeadingRad), 1e-6);
        // ...and the same shot from the far side arrives at the back of the cell.
        ShotAiming.Solution behind = ShotAiming.solve(138, 142, 0, 0, 0, 0, Alliance.RED, false);
        assertTrue(behind.statusText(), behind.ok);
        assertTrue(behind.statusText(), behind.fromBehind);
        assertFalse(behind.reachable);
        assertTrue("PHYSICS warns but never blocks the shot", behind.canFire());
    }

    @Test
    public void withNoShotSolutionPhysicsStillShootsAtTheTableSpeed() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.PHYSICS;
        // 40 in from the cell: at the fixed launch angle the ball would still be rising there, so no shot.
        double x = FieldConstants.aimX(Alliance.RED) - 24, y = FieldConstants.aimY(false) - 32;
        ShotAiming.Solution s = ShotAiming.solve(x, y, 0, 0, 0, 0, Alliance.RED, false);
        assertFalse(s.statusText(), s.ok);
        assertFalse(s.reachable);
        assertTrue("there is still a direction to turn toward", s.hasAim);
        double bearing = bearingDeg(x, y, Alliance.RED, false);
        assertEquals(bearing, Math.toDegrees(s.aimHeadingRad), 1e-9);
        assertEquals(bearing, s.aimErrorDeg, 1e-9);
        assertTrue(s.canFire());
        assertEquals(ShotTable.rpm(s.distanceIn), s.rpm, 1e-9);
        // the solver still reports that it has no answer
        ShotAiming.Solution facing = ShotAiming.solve(x, y, Math.toRadians(bearing), 0, 0, 0, Alliance.RED, false);
        assertEquals(0, facing.aimErrorDeg, 1e-9);
        assertFalse(facing.ok);
    }

    @Test
    public void tableModeStillBlocksAShotTheFlywheelCannotMake() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        ShooterTunables.TABLE_RPM = new double[]{9000, 9000};
        assertFalse(ShotAiming.solve(20, 20, 0, 0, 0, 0, Alliance.RED, false).canFire());
    }

    @Test
    public void aBadPoseGivesNoAim() {
        ShooterTunables.SHOT_SOURCE = ShotAiming.ShotSource.TABLE;
        assertFalse(ShotAiming.solve(Double.NaN, 20, 0, 0, 0, 0, Alliance.RED, false).hasAim);
        assertFalse(ShotAiming.solve(20, 20, Double.NaN, 0, 0, 0, Alliance.RED, false).hasAim);
    }

    @Test
    public void statusTextSaysWhyNot() {
        ShotAiming.Solution s = new ShotAiming.Solution();
        assertEquals("NO SHOT UNREACHABLE", s.statusText());
        s.ok = true;
        s.reachable = true;
        assertEquals("ok reachable", s.statusText());
        s.addReason("a");
        s.addReason("b");
        assertEquals("ok reachable: a; b", s.statusText());
    }
}
