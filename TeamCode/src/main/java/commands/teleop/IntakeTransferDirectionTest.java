package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.intake.Intake;
import commands.subsystems.transfer.Transfer;
import robot.RobotSettings;

/**
 * Finds which direction of each motor matches while intake and transfer drive the SAME axle.
 * Only one motor is ever powered (the other floats), because opposite directions would stall both.
 *
 * gamepad 1 (all hold to run):
 *   A / B                intake  forward / reverse
 *   X / Y                transfer forward / reverse
 *   dpad up / down       power +/- 0.1
 */
@TeleOp(name = "Intake Transfer Direction Test", group = "Test")
public class IntakeTransferDirectionTest extends LinearOpMode {
    private static final double START_POWER = 0.5;

    @Override
    public void runOpMode() {
        String intakeName = RobotSettings.Intake.MOTOR_NAME;
        String transferName = RobotSettings.Transfer.MOTOR_NAME;
        if (hardwareMap.tryGet(DcMotorEx.class, intakeName) == null
                || hardwareMap.tryGet(DcMotorEx.class, transferName) == null) {
            telemetry.addData("MISSING", "the configuration needs motors \"%s\" and \"%s\"", intakeName, transferName);
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                idle();
            }
            return;
        }
        // Brake mode on the idle motor would load the shared axle, whatever RobotSettings says.
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        hardwareMap.get(DcMotorEx.class, intakeName).setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        hardwareMap.get(DcMotorEx.class, transferName).setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        telemetry.addLine("A/B = intake fwd/rev, X/Y = transfer fwd/rev (hold), dpad = power");
        telemetry.update();
        waitForStart();

        double power = START_POWER;
        boolean lastUp = false, lastDown = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_up && !lastUp) power = Range.clip(power + 0.1, 0.1, 1.0);
                if (gamepad1.dpad_down && !lastDown) power = Range.clip(power - 0.1, 0.1, 1.0);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                int in = (gamepad1.a ? 1 : 0) - (gamepad1.b ? 1 : 0);
                int tr = (gamepad1.x ? 1 : 0) - (gamepad1.y ? 1 : 0);
                boolean conflict = (gamepad1.a || gamepad1.b) && (gamepad1.x || gamepad1.y);
                intake.setPower(conflict ? 0 : in * power);
                transfer.setPower(conflict ? 0 : tr * power);

                if (conflict) telemetry.addLine("STOPPED: press only intake (A/B) OR transfer (X/Y)");
                telemetry.addData("power setting", "%.1f", power);
                telemetry.addData("intake", "%.2f", intake.getPower());
                telemetry.addData("transfer", "%.2f", transfer.getPower());
                telemetry.update();
            }
        } finally {
            intake.stop();
            transfer.stop();
        }
    }
}
