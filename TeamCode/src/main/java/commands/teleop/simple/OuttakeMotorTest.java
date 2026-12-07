package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.flywheel.FlywheelTunables;

/** Runs only the outtake (flywheel) motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: outtake (flywheel)", group = "Test")
public class OuttakeMotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return FlywheelTunables.MOTOR_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return dir(FlywheelTunables.MOTOR_REVERSED);
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
