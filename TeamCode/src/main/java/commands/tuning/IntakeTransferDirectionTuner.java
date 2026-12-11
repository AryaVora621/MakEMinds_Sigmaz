package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import commands.subsystems.intake.IntakeTunables;
import commands.subsystems.transfer.TransferTunables;

/**
 * TUNE 02: intake + transfer direction. The two motors must spin in the SAME direction (both move balls toward the
 * shooter on "forward"); if they are set opposite they fight each other. Only these two motors are needed.
 *
 * gamepad 1:
 *   hold X            intake ONLY, forward
 *   hold Y            transfer ONLY, forward
 *   hold A            BOTH forward  (what the robot does when it collects / feeds)
 *   hold B            BOTH backward (what the robot does when it spits balls out)
 *   left bumper       flip the intake direction   (a trial: toggles, stays flipped)
 *   right bumper      flip the transfer direction (a trial: toggles, stays flipped)
 *   D-pad up / down   power +/- 0.05 (starts at 0.40)
 *
 * How to use it:
 *   1. Hold X. The intake must pull a ball IN. If it pushes it out, press the left bumper.
 *   2. Hold Y. The transfer must move the ball the same way, toward the shooter. If not, press the right bumper.
 *   3. Hold A. Both run together. The motor currents must stay about the same as when each ran alone; if they
 *      jump up and the motors growl, the two are fighting (one is still the wrong way round).
 *   4. Type the two "SET ..." lines from the screen into IntakeTunables / TransferTunables.
 */
@TeleOp(name = "Tune 02: Intake + Transfer Direction", group = "Tuning")
public class IntakeTransferDirectionTuner extends TuningOpMode {
    private static final double START_POWER = 0.40;
    /** Both-together current above this multiple of the alone currents is reported as "fighting". */
    private static final double FIGHT_RATIO = 1.6;

    @Override
    public void runOpMode() {
        DcMotorEx intake = motor(HardwareNames.INTAKE, IntakeTunables.MOTOR_REVERSED, false);
        DcMotorEx transfer = motor(HardwareNames.TRANSFER, TransferTunables.MOTOR_REVERSED, false);

        if (!waitForPlay("Tune 02: hold X = intake only, Y = transfer only, A = both forward, B = both backward.",
                "LB flips the intake, RB flips the transfer.")) return;

        Edge lb = new Edge(), rb = new Edge(), up = new Edge(), down = new Edge();
        boolean flipIntake = false, flipTransfer = false;
        double power = START_POWER;
        double aloneIntakeA = 0, aloneTransferA = 0, bothIntakeA = 0, bothTransferA = 0;   // smoothed amps

        try {
            while (opModeIsActive()) {
                if (lb.rose(gamepad1.left_bumper)) flipIntake = !flipIntake;
                if (rb.rose(gamepad1.right_bumper)) flipTransfer = !flipTransfer;
                power = TuningMath.adjust(power, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 0.05, 0, 1);

                // One shared direction for both motors, exactly like the IntakeTransfer subsystem.
                int dir = gamepad1.b ? -1 : (gamepad1.a || gamepad1.x || gamepad1.y) ? 1 : 0;
                boolean both = gamepad1.a || gamepad1.b;
                boolean runIntake = both || gamepad1.x;
                boolean runTransfer = both || gamepad1.y;
                double pi = runIntake ? dir * power * (flipIntake ? -1 : 1) : 0;
                double pt = runTransfer ? dir * power * (flipTransfer ? -1 : 1) : 0;
                setPower(intake, pi);
                setPower(transfer, pt);

                double ai = amps(intake), at = amps(transfer);
                if (both) {
                    bothIntakeA = smooth(bothIntakeA, ai);
                    bothTransferA = smooth(bothTransferA, at);
                } else {
                    if (runIntake) aloneIntakeA = smooth(aloneIntakeA, ai);
                    if (runTransfer) aloneTransferA = smooth(aloneTransferA, at);
                }

                showMissing();
                telemetry.addData("running", dir == 0 ? "nothing" : (both ? "BOTH " : runIntake ? "intake only " : "transfer only ")
                        + (dir > 0 ? "FORWARD" : "BACKWARD") + String.format(" at %.2f", power));
                telemetry.addData("intake", intake == null ? "MISSING" : String.format("power %+.2f  %.1f A  encoder %d%s",
                        pi, ai, intake.getCurrentPosition(), flipIntake ? "  (FLIPPED for this trial)" : ""));
                telemetry.addData("transfer", transfer == null ? "MISSING" : String.format("power %+.2f  %.1f A  encoder %d%s",
                        pt, at, transfer.getCurrentPosition(), flipTransfer ? "  (FLIPPED for this trial)" : ""));
                telemetry.addData("current alone (intake / transfer)", "%.1f A / %.1f A", aloneIntakeA, aloneTransferA);
                telemetry.addData("current together (intake / transfer)", "%.1f A / %.1f A", bothIntakeA, bothTransferA);
                boolean measured = aloneIntakeA > 0.05 && aloneTransferA > 0.05 && bothIntakeA > 0.05;
                if (measured && bothIntakeA + bothTransferA > FIGHT_RATIO * (aloneIntakeA + aloneTransferA)) {
                    telemetry.addLine("!! FIGHTING: together they draw much more current than alone. One motor is the wrong way round.");
                } else if (measured) {
                    telemetry.addLine("Currents together match alone: the two motors are helping each other.");
                } else {
                    telemetry.addLine("Run X, then Y, then A to compare the currents.");
                }
                telemetry.addLine("---- when both move balls toward the shooter on A, type these in ----");
                telemetry.addData("SET IntakeTunables.MOTOR_REVERSED", "= %b%s", IntakeTunables.MOTOR_REVERSED ^ flipIntake,
                        flipIntake ? "   (CHANGED)" : "   (already set)");
                telemetry.addData("SET TransferTunables.MOTOR_REVERSED", "= %b%s", TransferTunables.MOTOR_REVERSED ^ flipTransfer,
                        flipTransfer ? "   (CHANGED)" : "   (already set)");
                telemetry.update();
            }
        } finally {
            setPower(intake, 0);
            setPower(transfer, 0);
        }
    }

    private static double amps(DcMotorEx m) {
        if (m == null) return 0;
        try {
            return m.getCurrent(CurrentUnit.AMPS);
        } catch (RuntimeException e) {
            return 0;
        }
    }

    private static double smooth(double avg, double sample) {
        return avg == 0 ? sample : avg + 0.1 * (sample - avg);
    }
}
