package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import commands.subsystems.drivebase.DrivetrainTunables;

/** Runs only the back right motor. See {@link SingleMotorTest} for the controls. */
@TeleOp(name = "Motor Test: back right", group = "Test")
public class BackRightMotorTest extends SingleMotorTest {
    @Override
    protected String motorName() {
        return DrivetrainTunables.BACK_RIGHT_NAME;
    }

    @Override
    protected DcMotorSimple.Direction normalDirection() {
        return DrivetrainTunables.BACK_RIGHT_DIRECTION;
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
