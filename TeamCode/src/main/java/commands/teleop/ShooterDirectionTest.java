package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import robot.RobotSettings;

/**
 * Finds which way each shooter motor spins, and whether its encoder is plugged in. Only one motor is ever powered
 * (the other floats), because the two may share a wheel and opposite directions would stall both.
 * The motors are mounted to spin opposite to each other, so the configured MOTOR_REVERSED flags are applied here:
 * "forward" on shooterA (A) and on shooterB (X) must turn the wheel the SAME way, the shooting way.
 * If they turn it opposite ways, one flag is wrong. If both turn it backwards, flip both flags.
 *
 * gamepad 1 (all hold to run):
 *   A / B                shooterA  forward / reverse
 *   X / Y                shooterB  forward / reverse
 *   dpad up / down       power +/- 0.1
 */
@TeleOp(name = "Shooter Direction Test", group = "Test")
public class ShooterDirectionTest extends LinearOpMode {
    private static final double START_POWER = 0.3;
    private static final double MAX_POWER = 0.6;

    @Override
    public void runOpMode() {
        String nameA = RobotSettings.Flywheel.MOTOR_NAME;
        String nameB = RobotSettings.Flywheel.MOTOR_B_NAME;
        DcMotorEx a = hardwareMap.tryGet(DcMotorEx.class, nameA);
        DcMotorEx b = hardwareMap.tryGet(DcMotorEx.class, nameB);
        if (a == null || b == null) {
            telemetry.addData("MISSING", "the configuration needs motors \"%s\" and \"%s\"", nameA, nameB);
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                idle();
            }
            return;
        }
        a.setDirection(direction(RobotSettings.Flywheel.MOTOR_REVERSED));
        b.setDirection(direction(RobotSettings.Flywheel.MOTOR_B_REVERSED));
        for (DcMotorEx m : new DcMotorEx[] {a, b}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        telemetry.addLine("A/B = shooterA fwd/rev, X/Y = shooterB fwd/rev (hold), dpad = power");
        telemetry.update();
        waitForStart();

        double power = START_POWER;
        boolean lastUp = false, lastDown = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_up && !lastUp) power = Range.clip(power + 0.1, 0.1, MAX_POWER);
                if (gamepad1.dpad_down && !lastDown) power = Range.clip(power - 0.1, 0.1, MAX_POWER);
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                int pa = (gamepad1.a ? 1 : 0) - (gamepad1.b ? 1 : 0);
                int pb = (gamepad1.x ? 1 : 0) - (gamepad1.y ? 1 : 0);
                boolean conflict = (gamepad1.a || gamepad1.b) && (gamepad1.x || gamepad1.y);
                a.setPower(conflict ? 0 : pa * power);
                b.setPower(conflict ? 0 : pb * power);

                telemetry.addLine("A and X must turn the wheel the SAME way (shooting way)");
                telemetry.addData("reversed flags", "shooterA %b, shooterB %b",
                        RobotSettings.Flywheel.MOTOR_REVERSED, RobotSettings.Flywheel.MOTOR_B_REVERSED);
                if (conflict) telemetry.addLine("STOPPED: press only shooterA (A/B) OR shooterB (X/Y)");
                telemetry.addData("power setting", "%.1f", power);
                telemetry.addData("shooterA", "power %.2f, encoder %d, %.0f ticks/s",
                        a.getPower(), a.getCurrentPosition(), a.getVelocity());
                telemetry.addData("shooterB", "power %.2f, encoder %d, %.0f ticks/s",
                        b.getPower(), b.getCurrentPosition(), b.getVelocity());
                telemetry.update();
            }
        } finally {
            a.setPower(0);
            b.setPower(0);
        }
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
