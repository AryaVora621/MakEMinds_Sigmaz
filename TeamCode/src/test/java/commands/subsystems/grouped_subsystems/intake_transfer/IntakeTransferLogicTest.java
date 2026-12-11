package commands.subsystems.grouped_subsystems.intake_transfer;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import commands.subsystems.grouped_subsystems.intake_transfer.IntakeTransfer.Mode;

public class IntakeTransferLogicTest {
    @Test
    public void reversingOnlyInBackward() {
        assertTrue(IntakeTransfer.isReversingMode(Mode.BACKWARD));
        assertFalse(IntakeTransfer.isReversingMode(Mode.FORWARD));
        assertFalse(IntakeTransfer.isReversingMode(Mode.FEED));
        assertFalse(IntakeTransfer.isReversingMode(Mode.STOPPED));
    }

    @Test
    public void everyModeHasOneSharedDirectionForBothMotors() {
        // Both motors are commanded from this single value, so they can never be sent opposite ways.
        assertEquals(1, IntakeTransfer.direction(Mode.FORWARD));
        assertEquals(1, IntakeTransfer.direction(Mode.FEED));
        assertEquals(-1, IntakeTransfer.direction(Mode.BACKWARD));
        assertEquals(0, IntakeTransfer.direction(Mode.STOPPED));
    }
}
