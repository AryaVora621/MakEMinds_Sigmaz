package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.intake.Intake;
import commands.subsystems.transfer.Transfer;
import robot.RobotSettings;

/**
 * Intake and transfer motors driven together, for the build where both turn the SAME axle. Their directions are
 * matched in RobotSettings (MOTOR_REVERSED), so one signed power goes to both.
 *
 * gamepad 1:
 *   right trigger (hold)   forward, speed follows the trigger
 *   left trigger (hold)    reverse, speed follows the trigger
 *   A                      latch forward at the set power
 *   Y                      latch reverse at the set power
 *   B                      stop
 *   dpad up / down         set power +/- 0.1
 */
@TeleOp(name = "Intake Transfer Tester", group = "Test")
public class IntakeTransferTester extends LinearOpMode {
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
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, intakeName);
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, transferName);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        telemetry.addLine("RT/LT = hold forward/reverse, A/Y = latch, B = stop, dpad = power");
        telemetry.update();
        waitForStart();

        double set = START_POWER;
        int latch = 0;
        boolean lastUp = false, lastDown = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_up && !lastUp) set = Range.clip(set + 0.1, 0.1, 1.0);
                if (gamepad1.dpad_down && !lastDown) set = Range.clip(set - 0.1, 0.1, 1.0);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                if (gamepad1.a) latch = 1;
                if (gamepad1.y) latch = -1;
                if (gamepad1.b) latch = 0;

                double trigger = gamepad1.right_trigger - gamepad1.left_trigger;
                double power;
                if (gamepad1.b) {
                    power = 0;
                } else if (Math.abs(trigger) > 0.05) {
                    latch = 0;
                    power = trigger;
                } else {
                    power = latch * set;
                }
                intake.setPower(power);
                transfer.setPower(power);

                telemetry.addData("power", "%.2f (set %.1f)", power, set);
                telemetry.addData("ticks/s intake / turret encoder (transfer port)", "%.0f / %.0f",
                        intakeMotor.getVelocity(), transferMotor.getVelocity());
                telemetry.update();
            }
        } finally {
            intake.stop();
            transfer.stop();
        }
    }
}
