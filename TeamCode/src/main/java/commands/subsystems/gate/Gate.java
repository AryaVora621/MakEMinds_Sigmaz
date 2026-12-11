package commands.subsystems.gate;

import robot.HardwareNames;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.subsystems.servo.AxonServo;

/** Gate on an Axon servo. Starts closed. Call update() every loop. */
public class Gate {
    private final AxonServo servo;
    private final ElapsedTime dtTimer = new ElapsedTime();
    private double lastDtS = 0;
    private boolean open;

    public Gate(HardwareMap hw) {
        servo = new AxonServo(hw, HardwareNames.GATE_SERVO, HardwareNames.GATE_FEEDBACK);
        servo.setReversed(GateTunables.SERVO_REVERSED);
        close();
    }

    public void open() {
        open = true;
        servo.setTargetDeg(GateTunables.OPEN_DEG);
    }

    public void close() {
        open = false;
        servo.setTargetDeg(GateTunables.CLOSED_DEG);
    }

    public void toggle() {
        if (open) close(); else open();
    }

    public void update() {
        lastDtS = GateLogic.clampDt(dtTimer.seconds(), GateTunables.MAX_DT_S);
        dtTimer.reset();
        servo.update();
    }

    /** Capped time step of the last update (AxonServo keeps its own timer and cap). */
    public double getLastDtS() {
        return lastDtS;
    }

    /** Commanded state, not measured. */
    public boolean isOpen() {
        return open;
    }

    public boolean atTarget() {
        return servo.atTarget(GateTunables.AT_TARGET_TOL_DEG);
    }

    public boolean isStalled() {
        return servo.isStalled();
    }
}
