package commands.subsystems.grouped_subsystems.intake_transfer;

import com.qualcomm.robotcore.hardware.HardwareMap;

import commands.subsystems.intake.Intake;
import commands.subsystems.transfer.Transfer;

/**
 * Intake and transfer: two motors that ALWAYS spin in the same direction. Every command here goes to both motors
 * with the same sign, so one can never fight the other. No sensors.
 * Either one can be switched off; the other still works.
 *
 * "Same direction" means the same direction of ball travel. Whether that needs a motor's MOTOR_REVERSED flag set
 * depends on how each motor is mounted: check it with the "Tune 02: Intake + Transfer Direction" OpMode.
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

    /** Both motors pull balls in (toward the shooter). */
    public void forward() {
        apply(Mode.FORWARD);
    }

    /** Both motors push balls back out. */
    public void backward() {
        apply(Mode.BACKWARD);
    }

    public void stop() {
        apply(Mode.STOPPED);
    }

    /**
     * Runs intake+transfer forward to feed the shooter (the gate decides whether balls reach it). Safe to call every
     * loop. The feed lasts until the caller calls stop()/forward()/backward().
     */
    public void feed() {
        apply(Mode.FEED);
    }

    /** The one place the motors are commanded: both get the direction of the mode, never different ones. */
    private void apply(Mode m) {
        mode = m;
        int dir = direction(m);
        if (intake != null) {
            if (dir > 0) intake.forward(); else if (dir < 0) intake.backward(); else intake.stop();
        }
        if (transfer != null) {
            if (dir > 0) transfer.forward(); else if (dir < 0) transfer.backward(); else transfer.stop();
        }
    }

    /** Pure: the shared direction of both motors for a mode: +1 forward, -1 backward, 0 stopped. */
    static int direction(Mode mode) {
        switch (mode) {
            case FORWARD:
            case FEED:
                return 1;
            case BACKWARD:
                return -1;
            default:
                return 0;
        }
    }

    /** True while the motors are being driven backward (outtake). */
    public boolean isReversing() { return isReversingMode(mode); }

    public boolean isFeeding() { return mode == Mode.FEED; }

    /** True while the motors are commanded to run in either direction. */
    public boolean isRunning() { return direction(mode) != 0; }

    public boolean hasIntake() { return intake != null; }

    public boolean hasTransfer() { return transfer != null; }

    static boolean isReversingMode(Mode mode) { return mode == Mode.BACKWARD; }
}
