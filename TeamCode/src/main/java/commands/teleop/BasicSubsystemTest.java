package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.transfer.TransferTunables;

/**
 * Runs the intake, transfer and outtake (flywheel) as plain motors at a fixed power: no gate, no shot logic, no
 * speed control. Works whether or not the subsystems are ENABLED, and only needs these motors in the configuration.
 * A motor that is missing is reported and skipped.
 *
 * gamepad 1:
 *   left bumper    toggle the intake on / off
 *   right bumper   toggle the transfer on / off
 *   left trigger   toggle the outtake (flywheel) on / off
 *   X / Y / A      reverse the intake / transfer / outtake (toggle, works while running)
 *   B              reverse all three
 *   D-pad up/down  power +/- 0.05 (starts at START_POWER)
 *
 * The directions start the way the Tunables files say (MOTOR_REVERSED); the buttons flip them from there.
 * Nothing runs until you press a toggle. Keep hands clear: the flywheel can reach full speed.
 */
@TeleOp(name = "basic_subsytem_test", group = "Test")
public class BasicSubsystemTest extends LinearOpMode {
    /** Power the motors start at. Raise it with the D-pad. */
    private static final double START_POWER = 0.5;

    @Override
    public void runOpMode() {
        String[] label = {"intake", "transfer", "outtake"};
        String[] name = {IntakeTunables.MOTOR_NAME, TransferTunables.MOTOR_NAME, FlywheelTunables.MOTOR_NAME};
        boolean[] reversedInCode = {IntakeTunables.MOTOR_REVERSED, TransferTunables.MOTOR_REVERSED,
                FlywheelTunables.MOTOR_REVERSED};
        DcMotor[] motor = new DcMotor[3];
        for (int i = 0; i < 3; i++) {
            motor[i] = hardwareMap.tryGet(DcMotor.class, name[i]);
            if (motor[i] != null) {
                motor[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor[i].setDirection(reversedInCode[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
        }
        // second outtake motor, if there is one
        DcMotor outtakeB = hardwareMap.tryGet(DcMotor.class, FlywheelTunables.MOTOR_B_NAME);
        if (outtakeB != null) {
            outtakeB.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            outtakeB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            outtakeB.setDirection(FlywheelTunables.MOTOR_B_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        for (int i = 0; i < 3; i++) {
            telemetry.addData(label[i], motor[i] == null ? "MISSING: add motor \"" + name[i] + "\"" : "found");
        }
        telemetry.addData("outtake motor 2 (\"" + FlywheelTunables.MOTOR_B_NAME + "\")", outtakeB == null ? "not found (fine if you have one)" : "found");
        telemetry.addLine("Press PLAY. Nothing runs until you press a toggle.");
        telemetry.update();
        waitForStart();

        boolean[] on = new boolean[3];
        boolean[] flipped = new boolean[3];
        boolean[] wasToggle = new boolean[3];
        boolean[] wasFlip = new boolean[4];          // X, Y, A, B
        boolean upWas = false, downWas = false;
        double power = START_POWER;

        while (opModeIsActive()) {
            boolean[] toggle = {gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.left_trigger > 0.5};
            for (int i = 0; i < 3; i++) {
                if (toggle[i] && !wasToggle[i]) on[i] = !on[i];
                wasToggle[i] = toggle[i];
            }
            boolean[] flip = {gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b};
            for (int i = 0; i < 3; i++) {
                if (flip[i] && !wasFlip[i]) flipped[i] = !flipped[i];
            }
            if (flip[3] && !wasFlip[3]) {
                for (int i = 0; i < 3; i++) flipped[i] = !flipped[i];
            }
            System.arraycopy(flip, 0, wasFlip, 0, 4);

            if (gamepad1.dpad_up && !upWas) power += 0.05;
            if (gamepad1.dpad_down && !downWas) power -= 0.05;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            power = Range.clip(power, 0, 1);

            for (int i = 0; i < 3; i++) {
                double p = on[i] ? (flipped[i] ? -power : power) : 0;
                if (motor[i] != null) motor[i].setPower(p);
                if (i == 2 && outtakeB != null) outtakeB.setPower(p);
                telemetry.addData(label[i], motor[i] == null ? "MISSING" : !on[i] ? "off"
                        : (flipped[i] ? "REVERSED " : "forward ") + String.format("%.2f", power));
            }
            telemetry.addData("power (D-pad up/down)", "%.2f", power);
            telemetry.addLine("LB intake, RB transfer, LT outtake: toggle on/off. X/Y/A reverse each, B reverses all.");
            telemetry.update();
        }
        for (DcMotor m : motor) {
            if (m != null) m.setPower(0);
        }
        if (outtakeB != null) outtakeB.setPower(0);
    }
}
