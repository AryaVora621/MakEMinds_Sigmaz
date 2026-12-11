package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import commands.subsystems.flywheel.FlywheelTunables;

/**
 * TUNE 03: flywheel motor directions and encoders. Both motors are on the same shaft, so they must push the same
 * way and the encoder used for control must count UP when the wheel throws a ball out. Only the flywheel motors
 * are needed. KEEP HANDS, LOOSE ITEMS AND BALLS AWAY from the wheel.
 *
 * gamepad 1:
 *   hold X            motor A only
 *   hold Y            motor B only
 *   hold A            both motors
 *   left bumper       flip motor A (a trial: toggles)
 *   right bumper      flip motor B (a trial: toggles)
 *   D-pad up / down   power +/- 0.05 (starts at 0.20, capped at 0.50: this is a direction check, not a speed test)
 *
 * How to use it:
 *   1. Hold X. The wheel must turn the way that throws a ball OUT. If not, press the left bumper.
 *   2. Hold Y. Same check for motor B; press the right bumper if it turns the other way.
 *   3. Read the verdict lines: they compare the two encoders (both motors sit on one shaft, so while one motor
 *      drives, the other motor's encoder shows which way that motor thinks it is turning).
 *   4. Type the "SET ..." lines from the screen into FlywheelTunables.
 */
@TeleOp(name = "Tune 03: Flywheel Direction + Encoders", group = "Tuning")
public class FlywheelDirectionTuner extends TuningOpMode {
    private static final double START_POWER = 0.20, MAX_POWER = 0.50;
    /** Ticks/s below which an encoder counts as "not moving". */
    private static final double MOVING_TICKS_S = 100;

    @Override
    public void runOpMode() {
        DcMotorEx a = motor(HardwareNames.FLYWHEEL, FlywheelTunables.MOTOR_REVERSED, false);
        DcMotorEx b = motor(HardwareNames.FLYWHEEL_B, FlywheelTunables.MOTOR_B_REVERSED, false);

        if (!waitForPlay("Tune 03: KEEP CLEAR OF THE WHEEL. Hold X = motor A, Y = motor B, A = both.",
                "LB flips A, RB flips B.")) return;

        Edge lb = new Edge(), rb = new Edge(), up = new Edge(), down = new Edge();
        boolean flipA = false, flipB = false;
        double power = START_POWER;
        // What each encoder read while ONLY motor A / ONLY motor B was driving (0 = not seen yet).
        double aWhileA = 0, bWhileA = 0, aWhileB = 0, bWhileB = 0;

        try {
            while (opModeIsActive()) {
                if (lb.rose(gamepad1.left_bumper)) { flipA = !flipA; aWhileA = bWhileA = aWhileB = bWhileB = 0; }
                if (rb.rose(gamepad1.right_bumper)) { flipB = !flipB; aWhileA = bWhileA = aWhileB = bWhileB = 0; }
                power = TuningMath.adjust(power, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 0.05, 0, MAX_POWER);

                boolean runA = gamepad1.a || gamepad1.x;
                boolean runB = gamepad1.a || gamepad1.y;
                // The trial flip is applied to the motor DIRECTION (not the power sign) so the encoder flips with it,
                // exactly as it will once MOTOR_REVERSED is changed.
                if (a != null) a.setDirection(direction(FlywheelTunables.MOTOR_REVERSED ^ flipA));
                if (b != null) b.setDirection(direction(FlywheelTunables.MOTOR_B_REVERSED ^ flipB));
                setPower(a, runA ? power : 0);
                setPower(b, runB ? power : 0);

                double va = a == null ? 0 : a.getVelocity();
                double vb = b == null ? 0 : b.getVelocity();
                if (runA && !runB) { aWhileA = va; bWhileA = vb; }
                if (runB && !runA) { aWhileB = va; bWhileB = vb; }

                showMissing();
                telemetry.addData("running", runA && runB ? "BOTH" : runA ? "motor A only" : runB ? "motor B only" : "nothing");
                telemetry.addData("power", "%.2f", power);
                telemetry.addData("motor A (\"" + HardwareNames.FLYWHEEL + "\")", a == null ? "MISSING"
                        : String.format("%+.0f ticks/s = %+.0f rpm%s", va, rpm(va), flipA ? "  (FLIPPED for this trial)" : ""));
                telemetry.addData("motor B (\"" + HardwareNames.FLYWHEEL_B + "\")", b == null ? "MISSING"
                        : String.format("%+.0f ticks/s = %+.0f rpm%s", vb, rpm(vb), flipB ? "  (FLIPPED for this trial)" : ""));

                telemetry.addLine("---- verdict ----");
                if (Math.abs(aWhileA) < MOVING_TICKS_S && Math.abs(bWhileB) < MOVING_TICKS_S) {
                    telemetry.addLine("Hold X, then Y, to test each motor alone.");
                }
                if (Math.abs(aWhileA) >= MOVING_TICKS_S) {
                    telemetry.addLine(aWhileA > 0 ? "A encoder counts UP when A drives: good."
                            : "!! A encoder counts DOWN when A drives: its encoder cable is on another port or miswired.");
                    if (b != null) {
                        telemetry.addLine(Math.abs(bWhileA) < MOVING_TICKS_S
                                ? "B encoder does not move while A drives: B's encoder is NOT plugged in (keep VELOCITY_FROM_BOTH = false)."
                                : bWhileA > 0 ? "B agrees with A (same direction): good."
                                : "!! B is set OPPOSITE to A: press the right bumper to flip B.");
                    }
                }
                if (Math.abs(bWhileB) >= MOVING_TICKS_S && Math.abs(aWhileB) >= MOVING_TICKS_S && aWhileB < 0) {
                    telemetry.addLine("!! While B drives, A's encoder counts DOWN: the two motors push opposite ways.");
                }
                telemetry.addLine("---- when the wheel throws a ball OUT on both X and Y, type these in ----");
                telemetry.addData("SET FlywheelTunables.MOTOR_REVERSED", "= %b%s", FlywheelTunables.MOTOR_REVERSED ^ flipA,
                        flipA ? "   (CHANGED)" : "   (already set)");
                telemetry.addData("SET FlywheelTunables.MOTOR_B_REVERSED", "= %b%s", FlywheelTunables.MOTOR_B_REVERSED ^ flipB,
                        flipB ? "   (CHANGED)" : "   (already set)");
                telemetry.addData("FlywheelTunables.TICKS_PER_REV", "%.0f (rpm above assumes this; 28 = bare goBILDA/REV motor)",
                        FlywheelTunables.TICKS_PER_REV);
                telemetry.update();
            }
        } finally {
            setPower(a, 0);
            setPower(b, 0);
        }
    }

    private static double rpm(double ticksPerS) {
        return ticksPerS * 60.0 / FlywheelTunables.TICKS_PER_REV;
    }
}
