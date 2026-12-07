package commands.teleop.simple;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import commands.subsystems.drivebase.DrivetrainTunables;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.transfer.TransferTunables;

/**
 * Plain driving plus the motors, with no Limelight, no servos, no odometry and no Pedro. Every motor is optional:
 * a missing one is reported and skipped. Needs nothing but the motors in the configuration.
 *
 * gamepad 1:
 *   left stick         drive (forward / strafe)
 *   right stick X      turn
 *   right bumper       toggle intake + transfer (they share an axle)
 *   left bumper        hold to run intake + transfer backwards
 *   right trigger      toggle the outtake (flywheel) at OUTTAKE_POWER
 *   D-pad up / down    outtake power +/- 0.05
 *   X / Y / A          flip the direction of the intake / transfer / outtake (toggle, stays flipped)
 *   left trigger       slow mode (hold) for precise driving
 */
@TeleOp(name = "Simple TeleOp (motors only)", group = "Test")
public class SimpleTeleOp extends LinearOpMode {
    private static final double OUTTAKE_START_POWER = 0.6;
    private static final double SLOW_FACTOR = 0.4;

    private DcMotor motor(String name, DcMotorSimple.Direction direction, boolean brake) {
        DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
        if (m != null) {
            m.setDirection(direction);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        } else {
            telemetry.addData("MISSING motor", name);
        }
        return m;
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    @Override
    public void runOpMode() {
        DcMotor fl = motor(DrivetrainTunables.FRONT_LEFT_NAME, DrivetrainTunables.FRONT_LEFT_DIRECTION, true);
        DcMotor fr = motor(DrivetrainTunables.FRONT_RIGHT_NAME, DrivetrainTunables.FRONT_RIGHT_DIRECTION, true);
        DcMotor bl = motor(DrivetrainTunables.BACK_LEFT_NAME, DrivetrainTunables.BACK_LEFT_DIRECTION, true);
        DcMotor br = motor(DrivetrainTunables.BACK_RIGHT_NAME, DrivetrainTunables.BACK_RIGHT_DIRECTION, true);
        DcMotor intake = motor(IntakeTunables.MOTOR_NAME, dir(IntakeTunables.MOTOR_REVERSED), false);
        DcMotor transfer = motor(TransferTunables.MOTOR_NAME, dir(TransferTunables.MOTOR_REVERSED), false);
        DcMotor outtake = motor(FlywheelTunables.MOTOR_NAME, dir(FlywheelTunables.MOTOR_REVERSED), false);
        DcMotor outtakeB = motor(FlywheelTunables.MOTOR_B_NAME, dir(FlywheelTunables.MOTOR_B_REVERSED), false);
        telemetry.addLine("Press PLAY. (flywheel2 missing is fine if you only have one outtake motor)");
        telemetry.update();
        waitForStart();

        boolean feedOn = false, outtakeOn = false;
        boolean rbWas = false, rtWas = false, upWas = false, downWas = false;
        double outtakePower = OUTTAKE_START_POWER;
        boolean intakeFlip = false, transferFlip = false, outtakeFlip = false;
        boolean xWas = false, yWas = false, aWas = false;
        while (opModeIsActive()) {
            double scale = gamepad1.left_trigger > 0.5 ? SLOW_FACTOR : 1.0;
            double y = -gamepad1.left_stick_y * scale;
            double x = gamepad1.left_stick_x * scale;
            double turn = gamepad1.right_stick_x * scale;
            double[] p = {y + x + turn, y - x - turn, y - x + turn, y + x - turn};   // FL, FR, BL, BR
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(p[0]), Math.abs(p[1])),
                    Math.max(Math.abs(p[2]), Math.abs(p[3]))));
            if (fl != null) fl.setPower(p[0] / max);
            if (fr != null) fr.setPower(p[1] / max);
            if (bl != null) bl.setPower(p[2] / max);
            if (br != null) br.setPower(p[3] / max);

            if (gamepad1.right_bumper && !rbWas) feedOn = !feedOn;
            rbWas = gamepad1.right_bumper;
            boolean rt = gamepad1.right_trigger > 0.5;
            if (rt && !rtWas) outtakeOn = !outtakeOn;
            rtWas = rt;
            if (gamepad1.dpad_up && !upWas) outtakePower += 0.05;
            if (gamepad1.dpad_down && !downWas) outtakePower -= 0.05;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            outtakePower = Range.clip(outtakePower, 0, 1);

            if (gamepad1.x && !xWas) intakeFlip = !intakeFlip;
            if (gamepad1.y && !yWas) transferFlip = !transferFlip;
            if (gamepad1.a && !aWas) outtakeFlip = !outtakeFlip;
            xWas = gamepad1.x;
            yWas = gamepad1.y;
            aWas = gamepad1.a;

            double feed = gamepad1.left_bumper ? -1 : feedOn ? 1 : 0;
            if (intake != null) intake.setPower((intakeFlip ? -feed : feed) * IntakeTunables.POWER);
            if (transfer != null) transfer.setPower((transferFlip ? -feed : feed) * TransferTunables.POWER);
            double o = outtakeOn ? (outtakeFlip ? -outtakePower : outtakePower) : 0;
            if (outtake != null) outtake.setPower(o);
            if (outtakeB != null) outtakeB.setPower(o);

            telemetry.addData("intake + transfer", feed > 0 ? "forward" : feed < 0 ? "BACKWARD" : "off");
            telemetry.addData("outtake", outtakeOn ? String.format("on %.2f", outtakePower) : String.format("off (%.2f)", outtakePower));
            telemetry.addData("flipped", "intake %s, transfer %s, outtake %s", intakeFlip, transferFlip, outtakeFlip);
            telemetry.addData("slow mode", scale < 1 ? "on" : "off");
            telemetry.update();
        }
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br, intake, transfer, outtake, outtakeB}) {
            if (m != null) m.setPower(0);
        }
    }
}
