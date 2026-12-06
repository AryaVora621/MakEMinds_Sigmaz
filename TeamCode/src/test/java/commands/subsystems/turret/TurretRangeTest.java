package commands.subsystems.turret;

import commands.subsystems.servo.AxonServoTunables;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Hardware-free tests of the turret target clamp and the init settle time. */
public class TurretRangeTest {
    private double savedMin, savedMax;
    private double savedCenter;
    private boolean savedRev;
    private double savedTravel;

    @Before
    public void save() {
        savedMin = commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG;
        savedMax = commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG;
        savedCenter = commands.subsystems.turret.TurretTunables.CENTER_SERVO_DEG;
        savedRev = commands.subsystems.turret.TurretTunables.TURRET_REVERSED;
        savedTravel = commands.subsystems.servo.AxonServoTunables.TRAVEL_DEG;
        commands.subsystems.servo.AxonServoTunables.TRAVEL_DEG = 255;
    }

    @After
    public void restore() {
        commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG = savedMin;
        commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG = savedMax;
        commands.subsystems.turret.TurretTunables.CENTER_SERVO_DEG = savedCenter;
        commands.subsystems.turret.TurretTunables.TURRET_REVERSED = savedRev;
        commands.subsystems.servo.AxonServoTunables.TRAVEL_DEG = savedTravel;
    }

    @Test
    public void servoRangeAroundCentre() {
        double[] r = Turret.servoRange(127.5, 255, false);
        assertEquals(-127.5, r[0], 1e-9);
        assertEquals(127.5, r[1], 1e-9);
        r = Turret.servoRange(100, 255, false);
        assertEquals(-100, r[0], 1e-9);
        assertEquals(155, r[1], 1e-9);
        r = Turret.servoRange(100, 255, true);   // reversed: +turret = lower servo angle
        assertEquals(-155, r[0], 1e-9);
        assertEquals(100, r[1], 1e-9);
    }

    @Test
    public void limitsAreTheTighterOfSoftLimitAndServoTravel() {
        commands.subsystems.turret.TurretTunables.CENTER_SERVO_DEG = 127.5;
        commands.subsystems.turret.TurretTunables.TURRET_REVERSED = false;
        commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG = -125;
        commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG = 125;
        assertEquals(commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG, TurretLimits.min(), 0);
        assertEquals(commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG, TurretLimits.max(), 0);
        assertEquals(-125, Turret.minAngle(), 1e-9);
        assertEquals(125, Turret.maxAngle(), 1e-9);
        // Soft limits set wider than the servo travel must not let the target leave the servo travel.
        commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG = -180;
        commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG = 180;
        assertEquals(-127.5, Turret.minAngle(), 1e-9);
        assertEquals(127.5, Turret.maxAngle(), 1e-9);
        // An off-centre servo zero narrows one side.
        commands.subsystems.turret.TurretTunables.MIN_ANGLE_DEG = -125;
        commands.subsystems.turret.TurretTunables.MAX_ANGLE_DEG = 125;
        commands.subsystems.turret.TurretTunables.CENTER_SERVO_DEG = 100;
        assertEquals(-100, Turret.minAngle(), 1e-9);
        assertEquals(125, Turret.maxAngle(), 1e-9);
    }

    @Test
    public void clampKeepsNanAndClampsInfinity() {
        assertEquals(125, Turret.clamp(1e9, -125, 125), 0);
        assertEquals(-125, Turret.clamp(Double.NEGATIVE_INFINITY, -125, 125), 0);
        assertEquals(10, Turret.clamp(10, -125, 125), 0);
        assertTrue(Double.isNaN(Turret.clamp(Double.NaN, -125, 125)));
    }

    @Test
    public void settleTimeUsesKnownPositionOrWorstCase() {
        assertEquals(0.4, Turret.settleTimeS(0, true, 100, -125, 125, 250), 1e-9);
        assertEquals(0, Turret.settleTimeS(30, true, 30, -125, 125, 250), 1e-9);
        assertEquals(0.5, Turret.settleTimeS(0, false, 0, -125, 125, 250), 1e-9);    // unknown: from the far end
        assertEquals(0.8, Turret.settleTimeS(75, false, 0, -125, 125, 250), 1e-9);
        assertEquals(0, Turret.settleTimeS(0, false, 0, -125, 125, 0), 0);            // no estimate: no wait
        assertEquals(0, Turret.settleTimeS(0, true, Double.NaN, -125, 125, 250), 0);
    }
}
