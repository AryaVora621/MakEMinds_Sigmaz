package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

import commands.subsystems.flywheel.Flywheel;
import commands.subsystems.flywheel.FlywheelTunables;

/**
 * TUNE 04: flywheel feedforward (kS and kV), measured automatically. Run Tune 03 first so the directions are right.
 * KEEP HANDS, LOOSE ITEMS AND BALLS AWAY from the wheel: it runs up to high speed on its own.
 *
 * It drives the motors open loop (no PIDF) at a series of fixed voltages, waits for the speed to settle, and
 * records the speed at each. A straight line through those points is exactly the feedforward the controller needs:
 *     volts = kS + kV * speed          (speed in encoder ticks per second)
 * kS is the voltage that just overcomes friction; kV is the extra voltage per tick/s.
 *
 * gamepad 1:
 *   A   start the sweep (about 20 s)        B   stop at once
 *   X   apply the measured kS / kV to the running app, so "Tune 05: Flywheel PIDF" uses them straight away
 *       (lasts until the Robot Controller app restarts; type them into FlywheelTunables to keep them)
 *
 * A good result has R^2 above 0.99. A poor fit usually means the battery sagged or the wheel was rubbing.
 * The sweep stops early once the wheel passes 90% of the RPM limit, so it never over-speeds.
 * kA (voltage per tick/s^2) is not measured here: leave it, it only matters while the target is changing.
 */
@TeleOp(name = "Tune 04: Flywheel Feedforward (kS kV)", group = "Tuning")
public class FlywheelFeedforwardTuner extends TuningOpMode {
    /** Fraction of battery voltage applied at each step. */
    private static final double[] STEPS = {0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75, 0.85};
    private static final double SETTLE_S = 1.6, MEASURE_S = 0.8;

    @Override
    public void runOpMode() {
        DcMotorEx a = motor(HardwareNames.FLYWHEEL, FlywheelTunables.MOTOR_REVERSED, false);
        DcMotorEx b = motor(HardwareNames.FLYWHEEL_B, FlywheelTunables.MOTOR_B_REVERSED, false);
        VoltageSensor vs = battery();

        if (!waitForPlay("Tune 04: KEEP CLEAR OF THE WHEEL. A starts an automatic sweep, B stops it.",
                a == null ? "Cannot run: flywheel motor A is missing." : "Motor A found" + (b == null ? ", motor B missing (sweep runs on A alone)" : ", motor B found") + ".")) return;

        Edge aBtn = new Edge(), xBtn = new Edge();
        List<double[]> points = new ArrayList<>();        // {ticks/s, volts}
        boolean sweeping = false;
        int step = 0;
        ElapsedTime stepTimer = new ElapsedTime();
        double sumV = 0, sumVolts = 0;
        int samples = 0;
        String status = "ready: press A";
        TuningMath.Line fit = null;
        boolean applied = false;
        double maxTicks = 0.9 * Flywheel.maxRpm() * FlywheelTunables.TICKS_PER_REV / 60.0;

        try {
            while (opModeIsActive()) {
                if (gamepad1.b && sweeping) {
                    sweeping = false;
                    status = "stopped by B";
                }
                if (aBtn.rose(gamepad1.a) && !sweeping && a != null) {
                    sweeping = true;
                    step = 0;
                    points.clear();
                    fit = null;
                    applied = false;
                    samples = 0;
                    sumV = sumVolts = 0;
                    stepTimer.reset();
                    status = "sweeping";
                }

                double battery = volts(vs, FlywheelTunables.NOMINAL_VOLTAGE);
                double vel = a == null ? 0 : (FlywheelTunables.VELOCITY_FROM_BOTH && b != null
                        ? 0.5 * (a.getVelocity() + b.getVelocity()) : a.getVelocity());
                double power = 0;
                if (sweeping) {
                    power = STEPS[step];
                    double t = stepTimer.seconds();
                    if (t > SETTLE_S) {
                        sumV += vel;
                        sumVolts += power * battery;
                        samples++;
                    }
                    boolean tooFast = Math.abs(vel) > maxTicks;   // a reversed encoder reads negative
                    if (t > SETTLE_S + MEASURE_S || tooFast) {
                        if (samples > 0 && !tooFast) {
                            points.add(new double[]{sumV / samples, sumVolts / samples});
                        }
                        step++;
                        samples = 0;
                        sumV = sumVolts = 0;
                        stepTimer.reset();
                        if (step >= STEPS.length || tooFast) {
                            sweeping = false;
                            power = 0;
                            status = tooFast ? "done (stopped early at 90% of the RPM limit)" : "done";
                        }
                    }
                }
                setPower(a, power);
                setPower(b, power);

                if (!sweeping && fit == null && points.size() >= 2) {
                    double[] x = new double[points.size()], y = new double[points.size()];
                    for (int i = 0; i < points.size(); i++) {
                        x[i] = points.get(i)[0];
                        y[i] = points.get(i)[1];
                    }
                    fit = TuningMath.fitLine(x, y);
                }
                if (xBtn.rose(gamepad1.x) && fit != null && usable(fit)) {
                    FlywheelTunables.kS = Math.max(0, fit.intercept);
                    FlywheelTunables.kV = fit.slope;
                    applied = true;
                }

                showMissing();
                telemetry.addData("status", sweeping ? String.format("SWEEPING step %d of %d (power %.2f)  B = stop", step + 1, STEPS.length, power) : status);
                telemetry.addData("speed", "%.0f ticks/s = %.0f rpm", vel, vel * 60.0 / FlywheelTunables.TICKS_PER_REV);
                telemetry.addData("battery", vs == null ? "no sensor (assuming " + FlywheelTunables.NOMINAL_VOLTAGE + " V)" : String.format("%.2f V", battery));
                for (int i = 0; i < points.size(); i++) {
                    telemetry.addData("point " + (i + 1), "%.2f V -> %.0f ticks/s (%.0f rpm)", points.get(i)[1], points.get(i)[0],
                            points.get(i)[0] * 60.0 / FlywheelTunables.TICKS_PER_REV);
                }
                if (fit != null) {
                    if (!fit.valid()) {
                        telemetry.addLine("!! Could not fit a line (the wheel did not change speed). Check Tune 03 first.");
                    } else {
                        telemetry.addLine("---- type these into FlywheelTunables ----");
                        telemetry.addData("SET FlywheelTunables.kS", "= %.3f", Math.max(0, fit.intercept));
                        telemetry.addData("SET FlywheelTunables.kV", "= %.5f", fit.slope);
                        telemetry.addData("fit quality R^2", "%.4f  %s", fit.r2, fit.r2 >= 0.99 ? "(good)" : "(POOR: repeat with a full battery, check for rubbing)");
                        if (!usable(fit)) {
                            telemetry.addLine("!! kV is not positive: the encoder counts down while the wheel spins up. Run Tune 03.");
                        } else if (fit.intercept < 0) {
                            telemetry.addLine("Note: kS came out negative (the low-speed points are noisy). Use 0 for kS.");
                        }
                        telemetry.addLine(applied ? "Applied live: Tune 05 will use these until the app restarts."
                                : "X = apply live for Tune 05 (does not save: still type them in).");
                    }
                }
                telemetry.addData("in use now", "kS %.3f, kV %.5f", FlywheelTunables.kS, FlywheelTunables.kV);
                telemetry.update();
            }
        } finally {
            setPower(a, 0);
            setPower(b, 0);
        }
    }

    private static boolean usable(TuningMath.Line fit) {
        return fit.valid() && fit.slope > 0;
    }
}
