package commands.subsystems.grouped_subsystems.intake_transfer;

import com.qualcomm.robotcore.hardware.HardwareMap;

import commands.subsystems.intake.Intake;
import commands.subsystems.transfer.Transfer;

/**
 * Intake and transfer kept in sync: the transfer always runs in the same direction as the intake. No sensors.
 * Either one can be switched off; the other still works.
 */
public class IntakeTransfer {
    enum Mode { STOPPED, FORWARD, BACKWARD, FEED }

    private final Intake intake;
    private final Transfer transfer;
    private Mode mode = Mode.STOPPED;

    /** A part passed as false is never built. */
    public IntakeTransfer(HardwareMap hardwareMap, boolean hasIntake, boolean hasTransfer) {
        intake = hasIntake ? new Intake(hardwareMap) : null;
        transfer = hasTransfer ? new Transfer(hardwareMap) : null;
    }

    public void forward() {
        mode = Mode.FORWARD;
        if (intake != null) intake.forward();
        if (transfer != null) transfer.forward();
    }

    public void backward() {
        mode = Mode.BACKWARD;
        if (intake != null) intake.backward();
        if (transfer != null) transfer.backward();
    }

    public void stop() {
        mode = Mode.STOPPED;
        if (intake != null) intake.stop();
        if (transfer != null) transfer.stop();
    }

    /**
     * Runs intake+transfer forward to feed the shooter (the gate decides whether balls reach it). Safe to call every
     * loop. The feed lasts until the caller calls stop()/forward()/backward().
     */
    public void feed() {
        mode = Mode.FEED;
        if (intake != null) intake.forward();
        if (transfer != null) transfer.forward();
    }

    /** True while the intake is being driven backward (outtake). */
    public boolean isReversing() { return isReversingMode(mode); }

    public boolean isFeeding() { return mode == Mode.FEED; }

    static boolean isReversingMode(Mode mode) { return mode == Mode.BACKWARD; }
}
