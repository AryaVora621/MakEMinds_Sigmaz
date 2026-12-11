package commands.subsystems.grouped_subsystems.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class AimAssistTest {
    private static final double KP = 0.02, MIN = 0.08, MAX = 0.6, DEADBAND = 1.0;

    @Test
    public void positiveErrorTurnsCounterClockwise() {
        // Drivebase.drive takes clockwise-positive turn, so a counter-clockwise turn is a NEGATIVE command.
        assertEquals(-0.4, AimAssist.turnCommand(20, KP, MIN, MAX, DEADBAND), 1e-12);
        assertEquals(0.4, AimAssist.turnCommand(-20, KP, MIN, MAX, DEADBAND), 1e-12);
    }

    @Test
    public void powerIsCappedAndNeverBelowTheMinimumOutsideTheDeadband() {
        assertEquals(-MAX, AimAssist.turnCommand(170, KP, MIN, MAX, DEADBAND), 1e-12);
        assertEquals(MAX, AimAssist.turnCommand(-170, KP, MIN, MAX, DEADBAND), 1e-12);
        assertEquals("2 deg * kP = 0.04 is raised to the minimum", -MIN, AimAssist.turnCommand(2, KP, MIN, MAX, DEADBAND), 1e-12);
    }

    @Test
    public void insideTheDeadbandOrWithABadErrorItDoesNotTurn() {
        assertEquals(0, AimAssist.turnCommand(0.9, KP, MIN, MAX, DEADBAND), 0);
        assertEquals(0, AimAssist.turnCommand(-1.0, KP, MIN, MAX, DEADBAND), 0);
        assertEquals(0, AimAssist.turnCommand(Double.NaN, KP, MIN, MAX, DEADBAND), 0);
        assertEquals(0, AimAssist.turnCommand(Double.POSITIVE_INFINITY, KP, MIN, MAX, DEADBAND), 0);
    }

    @Test
    public void badGainsCannotProduceAnOutOfRangeCommand() {
        assertEquals(-1, AimAssist.turnCommand(90, 5, 0.1, 7, 1), 1e-12);        // max clamped to 1
        assertEquals(-0.3, AimAssist.turnCommand(90, 0.02, 0.9, 0.3, 1), 1e-12);  // min above max: max wins
        assertEquals(-0.4, AimAssist.turnCommand(20, -0.02, 0.08, 0.6, 1), 1e-12); // a negative kP cannot reverse the turn
    }

    @Test
    public void shooterCountsAsAimedInsideTheTolerance() {
        assertTrue(Shooter.isAimed(2.9, 3));
        assertTrue(Shooter.isAimed(-3, 3));
        assertFalse(Shooter.isAimed(3.1, 3));
        assertFalse(Shooter.isAimed(Double.NaN, 3));
    }
}
