package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import robot.RobotSettings;

/**
 * Intake + transfer and both shooter motors, with directions from RobotSettings. Open-loop power, no PIDF.
 * Run the two direction tests first: a wrong direction flag makes a pair of motors fight each other.
 *
 * gamepad 1 (hold to run):
 *   right / left bumper     intake and transfer forward / reverse
 *   right / left trigger    shooter forward / reverse, speed follows the trigger up to the shooter limit
 *   dpad up / down          shooter limit +/- 0.1 (starts at 0.5, max 0.8)
 */
@TeleOp(name = "Intake Shooter Tester", group = "Test")
public class IntakeShooterTester extends LinearOpMode {
    private static final double START_LIMIT = 0.5;
    private static final double MAX_LIMIT = 0.8;

    @Override
    public void runOpMode() {
        DcMotorEx intake = motor(RobotSettings.Intake.MOTOR_NAME, RobotSettings.Intake.MOTOR_REVERSED);
        DcMotorEx transfer = motor(RobotSettings.Transfer.MOTOR_NAME, RobotSettings.Transfer.MOTOR_REVERSED);
        DcMotorEx shooterA = motor(RobotSettings.Flywheel.MOTOR_NAME, RobotSettings.Flywheel.MOTOR_REVERSED);
        DcMotorEx shooterB = motor(RobotSettings.Flywheel.MOTOR_B_NAME, RobotSettings.Flywheel.MOTOR_B_REVERSED);
        // A pair only runs when both of its motors are configured.
        boolean feedOk = intake != null && transfer != null;
        boolean shooterOk = shooterA != null && shooterB != null;

        telemetry.addData("intake + transfer", feedOk ? "ok" : "MISSING a motor");
        telemetry.addData("shooterA + shooterB", shooterOk ? "ok" : "MISSING a motor");
        telemetry.addLine("Bumpers = intake/transfer, triggers = shooter. Keep clear of the wheel.");
        telemetry.update();
        waitForStart();

        double limit = START_LIMIT;
        boolean lastUp = false, lastDown = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_up && !lastUp) limit = Range.clip(limit + 0.1, 0.1, MAX_LIMIT);
                if (gamepad1.dpad_down && !lastDown) limit = Range.clip(limit - 0.1, 0.1, MAX_LIMIT);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                int feed = (gamepad1.right_bumper ? 1 : 0) - (gamepad1.left_bumper ? 1 : 0);
                double trigger = gamepad1.right_trigger - gamepad1.left_trigger;
                double shoot = Math.abs(trigger) > 0.05 ? trigger * limit : 0;

                if (feedOk) {
                    intake.setPower(feed * RobotSettings.Intake.POWER);
                    transfer.setPower(feed * RobotSettings.Transfer.POWER);
                }
                if (shooterOk) {
                    shooterA.setPower(shoot);
                    shooterB.setPower(shoot);
                }

                telemetry.addData("intake/transfer", feedOk ? feed > 0 ? "forward" : feed < 0 ? "reverse" : "off" : "MISSING");
                telemetry.addData("shooter", shooterOk ? String.format("power %.2f (limit %.1f)", shoot, limit) : "MISSING");
                if (shooterOk) {
                    telemetry.addData("shooter ticks/s A / B", "%.0f / %.0f", shooterA.getVelocity(), shooterB.getVelocity());
                }
                telemetry.update();
            }
        } finally {
            for (DcMotorEx m : new DcMotorEx[] {intake, transfer, shooterA, shooterB}) {
                if (m != null) m.setPower(0);
            }
        }
    }

    /** Null if the motor is not in the configuration. */
    private DcMotorEx motor(String name, boolean reversed) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }
}
