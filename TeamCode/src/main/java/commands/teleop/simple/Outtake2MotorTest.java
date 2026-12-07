package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.flywheel.FlywheelTunables;

/** Runs only the outtake 2 (flywheel2) motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: outtake 2 (flywheel2)", group = "Test")
public class Outtake2MotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return FlywheelTunables.MOTOR_B_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return dir(FlywheelTunables.MOTOR_B_REVERSED);
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
