package commands.autonomous;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ChassisAimTest {
    @Test
    public void firstAimAlwaysHolds() {
        assertTrue(ChassisAim.needsRehold(Double.NaN, 0.3, 1.0));
    }

    @Test
    public void smallChangesDoNotRestartTheHold() {
        assertFalse(ChassisAim.needsRehold(1.0, 1.0 + Math.toRadians(0.5), 1.0));
        assertTrue(ChassisAim.needsRehold(1.0, 1.0 + Math.toRadians(1.5), 1.0));
    }

    @Test
    public void differenceIsTakenTheShortWayRound() {
        // 179 deg and -179 deg are 2 deg apart, not 358.
        assertFalse(ChassisAim.needsRehold(Math.toRadians(179), Math.toRadians(-179), 3.0));
        assertTrue(ChassisAim.needsRehold(Math.toRadians(179), Math.toRadians(-179), 1.0));
    }

    @Test
    public void nanAimNeverHolds() {
        assertFalse(ChassisAim.needsRehold(Double.NaN, Double.NaN, 1.0));
        assertFalse(ChassisAim.needsRehold(0.5, Double.POSITIVE_INFINITY, 1.0));
    }
}
