package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.intake.IntakeTunables;

/** Runs only the intake motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: intake", group = "Test")
public class IntakeMotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return IntakeTunables.MOTOR_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return dir(IntakeTunables.MOTOR_REVERSED);
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
