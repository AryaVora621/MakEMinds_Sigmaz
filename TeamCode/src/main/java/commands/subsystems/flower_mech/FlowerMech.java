package commands.subsystems.flower_mech;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.subsystems.servo.AxonServo;

/**
 * Arm that comes down to empty the flowers, on one Axon servo (FlowerMechTunables.SERVO_COUNT = 1, the current robot) or
 * two in sync (B mirrored). deploy() -> DEPLOYING -> DWELL -> STOWING -> STOWED automatically. Call update() every loop.
 * All servos are commanded with the same progress fraction (0 = stow, 1 = deploy).
 * Decisions live in FlowerMechLogic (hardware-free, unit tested). Feedback faults only run while
 * moving with trusted feedback on every servo; otherwise it runs open-loop on the slew and dwell timers
 * (the physical servo is assumed to keep up with FlowerMechTunables.SLEW_DEG_PER_S). The A/B sync check needs two servos.
 */
public class FlowerMech {
    private final AxonServo a, b;
    private final FlowerMechLogic logic = new FlowerMechLogic();
    private final ElapsedTime dtTimer = new ElapsedTime();

    public FlowerMech(HardwareMap hw) {
        a = new AxonServo(hw, FlowerMechTunables.SERVO_A_NAME, FlowerMechTunables.FEEDBACK_A_NAME);
        if (FlowerMechTunables.SERVO_COUNT >= 2) {
            b = new AxonServo(hw, FlowerMechTunables.SERVO_B_NAME, FlowerMechTunables.FEEDBACK_B_NAME);
            b.setReversed(FlowerMechTunables.SERVO_B_REVERSED);
        } else {
            b = null;
        }
        command(0);
    }

    public void deploy() {
        logic.deploy();
    }

    /** Stows, also cancelling a deploy or dwell in progress. */
    public void stow() {
        logic.stow();
    }

    public void toggle() {
        if (logic.getState() == FlowerMechLogic.State.STOWED) deploy(); else stow();
    }

    /** Clears a fault and heads back to stow; no re-fault during FlowerMechTunables.FAULT_GRACE_S. */
    public void clearFault() {
        applyTunables();
        logic.clearFault();
    }

    public void update() {
        double dt = Math.min(dtTimer.seconds(), FlowerMechTunables.MAX_DT_S);
        dtTimer.reset();
        a.update();
        if (b != null) b.update();
        applyTunables();

        double p = logic.update(dt, trusted(), atTarget(), stalled(), syncDiff());
        // NaN = faulted: servos keep their own last commanded target (no measured-angle hold)
        if (!Double.isNaN(p)) command(p);
    }

    public boolean isDeployed() {
        return logic.isDeployed(trusted(), atTarget());
    }

    /** True while moving, dwelling or stowing. */
    public boolean isBusy() {
        return logic.getState() != FlowerMechLogic.State.STOWED
                && logic.getState() != FlowerMechLogic.State.FAULTED;
    }

    public boolean isFaulted() {
        return logic.getState() == FlowerMechLogic.State.FAULTED;
    }

    public String getState() {
        return logic.getState().name();
    }

    private void applyTunables() {
        logic.slewDegPerS = FlowerMechTunables.SLEW_DEG_PER_S;
        logic.spanDeg = FlowerMechTunables.A_DEPLOY_DEG - FlowerMechTunables.A_STOW_DEG;
        logic.dwellMs = FlowerMechTunables.DWELL_MS;
        logic.syncTolDeg = FlowerMechTunables.SYNC_TOL_DEG;
        logic.syncFaultMs = FlowerMechTunables.SYNC_FAULT_MS;
        logic.faultGraceS = FlowerMechTunables.FAULT_GRACE_S;
        logic.maxDtS = FlowerMechTunables.MAX_DT_S;
        logic.arriveTimeoutMs = FlowerMechTunables.ARRIVE_TIMEOUT_MS;
    }

    private void command(double p) {
        a.setTargetDeg(FlowerMechTunables.A_STOW_DEG + p * (FlowerMechTunables.A_DEPLOY_DEG - FlowerMechTunables.A_STOW_DEG));
        if (b != null) b.setTargetDeg(FlowerMechTunables.B_STOW_DEG + p * (FlowerMechTunables.B_DEPLOY_DEG - FlowerMechTunables.B_STOW_DEG));
    }

    private boolean trusted() {
        return a.feedbackTrusted() && (b == null || b.feedbackTrusted());
    }

    private boolean atTarget() {
        return a.atTarget(FlowerMechTunables.AT_TARGET_TOL_DEG) && (b == null || b.atTarget(FlowerMechTunables.AT_TARGET_TOL_DEG));
    }

    private boolean stalled() {
        return a.isStalled() || (b != null && b.isStalled());
    }

    /** A/B disagreement in A degrees, NaN when not measurable. */
    private double syncDiff() {
        if (b == null || !trusted()) return Double.NaN;
        if (FlowerMechTunables.A_DEPLOY_DEG == FlowerMechTunables.A_STOW_DEG || FlowerMechTunables.B_DEPLOY_DEG == FlowerMechTunables.B_STOW_DEG) return Double.NaN; // no span: not measurable
        double fa = (a.getPositionDeg() - FlowerMechTunables.A_STOW_DEG) / (FlowerMechTunables.A_DEPLOY_DEG - FlowerMechTunables.A_STOW_DEG);
        double fb = (b.getPositionDeg() - FlowerMechTunables.B_STOW_DEG) / (FlowerMechTunables.B_DEPLOY_DEG - FlowerMechTunables.B_STOW_DEG);
        return Math.abs(fa - fb) * Math.abs(FlowerMechTunables.A_DEPLOY_DEG - FlowerMechTunables.A_STOW_DEG);
    }
}
