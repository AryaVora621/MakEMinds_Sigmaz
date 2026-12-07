package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.drivebase.DrivetrainTunables;

/** Runs only the front left motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: front left", group = "Test")
public class FrontLeftMotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return DrivetrainTunables.FRONT_LEFT_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return DrivetrainTunables.FRONT_LEFT_DIRECTION;
    }

    @Override
    protected boolean canFlipDirection() {
        return false;
    }

    @Override
    protected double startPower() {
        return 0.3;
    }
}
