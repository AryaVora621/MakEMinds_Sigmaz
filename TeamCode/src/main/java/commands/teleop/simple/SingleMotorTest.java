package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

/**
 * Runs ONE motor on its own, as a plain motor: no other subsystem, no gate, no servo, no Limelight. The subclasses
 * (one file per motor) only give the config name and the direction the code normally uses. Abstract, so this class
 * does not appear on the Driver Station.
 *
 * gamepad 1:
 *   A              toggle the motor on / off
 *   B              flip the direction (toggle, works while running; not on the drive motors)
 *   hold right bumper   run only while held (ignores the A toggle)
 *   D-pad up/down  power +/- 0.05 (starts at 1.0, i.e. 100%; 0.3 for the drive motors)
 *
 * The screen shows the encoder count. Forward should make it rise; if it falls while the motor runs "forward",
 * the direction setting for that motor in its Tunables file is the wrong way round.
 */
public abstract class SingleMotorTest extends LinearOpMode {
    protected abstract String motorName();

    /** The direction the code normally gives this motor. */
    protected abstract DcMotorSimple.Direction normalDirection();

    /** Whether B flips the direction. True for the intake, transfer and outtake; false for the drive motors. */
    protected boolean canFlipDirection() {
        return true;
    }

    /** Power the test starts at. */
    protected double startPower() {
        return 1.0;
    }

    @Override
    public void runOpMode() {
        DcMotor motor = hardwareMap.tryGet(DcMotor.class, motorName());
        if (motor == null) {
            while (!isStopRequested()) {
                telemetry.addLine("MISSING: add a motor named \"" + motorName() + "\" to the robot configuration.");
                telemetry.update();
                sleep(100);
            }
            return;
        }
        motor.setDirection(normalDirection());
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        telemetry.addData("motor", motorName());
        telemetry.addLine("Press PLAY. Nothing runs until you press A (or hold the right bumper).");
        telemetry.update();
        waitForStart();

        boolean on = false, reversed = false;
        boolean aWas = false, bWas = false, upWas = false, downWas = false;
        double power = startPower();
        while (opModeIsActive()) {
            if (gamepad1.a && !aWas) on = !on;
            if (canFlipDirection() && gamepad1.b && !bWas) reversed = !reversed;
            if (gamepad1.dpad_up && !upWas) power += 0.05;
            if (gamepad1.dpad_down && !downWas) power -= 0.05;
            aWas = gamepad1.a;
            bWas = gamepad1.b;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            power = Range.clip(power, 0, 1);

            boolean running = on || gamepad1.right_bumper;
            motor.setPower(running ? (reversed ? -power : power) : 0);

            telemetry.addData("motor", motorName());
            telemetry.addData("state", running ? (reversed ? "REVERSED " : "forward ") + String.format("%.2f", power) : "off");
            telemetry.addData("encoder", motor.getCurrentPosition());
            telemetry.addLine(canFlipDirection() ? "A on/off, B flip direction, hold RB to run, D-pad changes power"
                    : "A on/off, hold RB to run, D-pad changes power (no direction flip on drive motors)");
            telemetry.update();
        }
        motor.setPower(0);
    }
}
