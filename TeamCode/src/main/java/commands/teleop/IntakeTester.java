package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.intake.Intake;
import robot.RobotSettings;

/**
 * Intake motor only, so the intake can be tried on a robot that has nothing else configured.
 *
 * gamepad 1:
 *   right trigger (hold)   forward, speed follows the trigger
 *   left trigger (hold)    reverse, speed follows the trigger
 *   A                      latch forward at the set power
 *   Y                      latch reverse at the set power
 *   B                      stop
 *   dpad up / down         set power +/- 0.1
 */
@TeleOp(name = "Intake Tester", group = "Test")
public class IntakeTester extends LinearOpMode {
    @Override
    public void runOpMode() {
        String name = RobotSettings.Intake.MOTOR_NAME;
        // Checked first so a missing config entry shows a readable message instead of a crash.
        if (hardwareMap.tryGet(DcMotorEx.class, name) == null) {
            telemetry.addData("MISSING", "add a motor named \"%s\" to the robot configuration", name);
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                idle();
            }
            return;
        }
        Intake intake = new Intake(hardwareMap);
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        telemetry.addLine("Intake Tester: RT/LT = hold forward/reverse, A/Y = latch, B = stop, dpad = power");
        telemetry.update();
        waitForStart();

        double set = RobotSettings.Intake.POWER;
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
                if (Math.abs(trigger) > 0.05) {
                    latch = 0;
                    intake.setPower(trigger);
                } else {
                    intake.setPower(gamepad1.b ? 0 : latch * set);
                }

                telemetry.addData("power", "%.2f (set %.1f)", intake.getPower(), set);
                telemetry.addData("encoder ticks/s", "%.0f", motor.getVelocity());
                telemetry.update();
            }
        } finally {
            intake.stop();
        }
    }
}
