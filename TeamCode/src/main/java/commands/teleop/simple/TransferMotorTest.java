package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.transfer.TransferTunables;

/** Runs only the transfer motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: transfer", group = "Test")
public class TransferMotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return TransferTunables.MOTOR_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return dir(TransferTunables.MOTOR_REVERSED);
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
