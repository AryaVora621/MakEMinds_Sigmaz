package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.subsystems.flywheel.Flywheel;
import commands.subsystems.flywheel.FlywheelTunables;
import commands.subsystems.gate.Gate;
import commands.subsystems.grouped_subsystems.intake_transfer.IntakeTransfer;

/**
 * TUNE 05: flywheel velocity PIDF, live. Run Tune 03 (directions) and Tune 04 (kS, kV) first.
 * KEEP HANDS, LOOSE ITEMS AND BALLS AWAY from the wheel.
 *
 * It runs the real Flywheel subsystem, so what you see is what TeleOp gets. Gains change in the running app the
 * moment you press a button; type the final values into FlywheelTunables to keep them.
 *
 * gamepad 1:
 *   A                  spin up to the target            B   stop
 *   X                  jump between the LOW and HIGH target (a step test: watch rise time and overshoot)
 *   D-pad up / down    target +/- 100 rpm
 *   left / right bumper   choose which gain to change (kP, kI, kD, kV, kS, kA)
 *   D-pad right / left    chosen gain up / down by 10% (or one small step if it is 0)
 *   Y                  set the chosen gain to 0
 *   hold right trigger feed a ball (intake + transfer forward, gate open) to see the speed dip and recovery.
 *                      Only if those are in the robot configuration; the flywheel must be at speed.
 *                      The gate servo does not move until the first feed (run Tune 06 before using it).
 *
 * How to tune:
 *   1. With kP = kI = kD = 0 the wheel should already settle close to the target on kS + kV alone. If it settles
 *      low, raise kV; high, lower it.
 *   2. Raise kP until the step (X) is fast with little overshoot. Too much kP = the speed hunts up and down.
 *   3. Feed a ball. If the dip recovers too slowly, a little more kP. Use kI only if a steady error remains.
 */
@TeleOp(name = "Tune 05: Flywheel PIDF", group = "Tuning")
public class FlywheelPidfTuner extends TuningOpMode {
    private static final String[] GAIN = {"kP", "kI", "kD", "kV", "kS", "kA"};
    /** Step used when a gain is 0 (10% of nothing is nothing). */
    private static final double[] BASE_STEP = {0.0005, 0.0005, 0.00005, 0.0002, 0.02, 0.0001};
    private static final double LOW_RPM = 3000, HIGH_RPM = 4000;

    @Override
    public void runOpMode() {
        Flywheel fw = null;
        try {
            fw = new Flywheel(hardwareMap);
        } catch (RuntimeException e) {
            note("flywheel motor A \"" + HardwareNames.FLYWHEEL + "\"");
        }
        // Optional: something to feed a ball with. Missing parts just disable the feed test.
        IntakeTransfer feeder = null;
        Gate gate = null;
        boolean hasIntake = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.DcMotorEx.class, HardwareNames.INTAKE) != null;
        boolean hasTransfer = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.DcMotorEx.class, HardwareNames.TRANSFER) != null;
        if (hasIntake || hasTransfer) {
            feeder = new IntakeTransfer(hardwareMap, hasIntake, hasTransfer);
        }
        try {
            gate = new Gate(hardwareMap);
        } catch (RuntimeException e) {
            gate = null;
        }
        VoltageSensor vs = battery();

        if (!waitForPlay("Tune 05: KEEP CLEAR OF THE WHEEL. A = spin, B = stop, X = step, bumpers pick a gain, D-pad left/right change it.",
                "Feed test (hold right trigger): " + (feeder == null ? "not available (no intake/transfer motor found)"
                        : gate == null ? "intake/transfer found, no gate servo" : "intake/transfer and gate found"))) return;

        Edge x = new Edge(), y = new Edge(), up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge(),
                lb = new Edge(), rb = new Edge();
        boolean spin = false;
        double target = LOW_RPM;
        int sel = 0;
        // 50 rpm is "close enough" for the step-response numbers.
        TuningMath.StepResponse response = new TuningMath.StepResponse(50);
        ElapsedTime clock = new ElapsedTime();
        boolean wasFeeding = false;
        boolean gateUsed = false;

        try {
            while (opModeIsActive()) {
                boolean wasSpinning = spin;
                if (gamepad1.b) spin = false;
                else if (gamepad1.a) spin = true;
                // A new spin-up is a new step; the last run's numbers stay on screen while stopped.
                if (spin && !wasSpinning) response = new TuningMath.StepResponse(50);
                if (x.rose(gamepad1.x)) target = target >= (LOW_RPM + HIGH_RPM) / 2 ? LOW_RPM : HIGH_RPM;
                target = TuningMath.adjust(target, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 100,
                        FlywheelTunables.MIN_RPM, Flywheel.maxRpm());
                if (rb.rose(gamepad1.right_bumper)) sel = (sel + 1) % GAIN.length;
                if (lb.rose(gamepad1.left_bumper)) sel = (sel + GAIN.length - 1) % GAIN.length;
                boolean inc = right.rose(gamepad1.dpad_right), dec = left.rose(gamepad1.dpad_left);
                if (inc || dec) {
                    double g = gain(sel);
                    double step = g == 0 ? BASE_STEP[sel] : Math.abs(g) * 0.10;
                    setGain(sel, Math.max(0, g + (inc ? step : -step)));
                }
                if (y.rose(gamepad1.y)) setGain(sel, 0);

                boolean feeding = false;
                if (fw != null) {
                    fw.setTargetRpm(spin ? target : 0);
                    fw.update();
                    feeding = gamepad1.right_trigger > 0.5 && feeder != null && spin && (fw.atTarget() || wasFeeding);
                }
                if (feeder != null) {
                    if (feeding) feeder.feed(); else feeder.stop();
                }
                // The gate servo is left alone until the first feed: before Tune 06 its positions are placeholders,
                // and nothing here may move before a button asks for it.
                gateUsed |= feeding;
                if (gate != null && gateUsed) {
                    if (feeding) gate.open(); else gate.close();
                    gate.update();
                }
                if (feeding && !wasFeeding) response.clearExtremes();   // measure the dip of this feed only
                wasFeeding = feeding;

                double rpm = fw == null ? 0 : fw.getRpm();
                if (spin) response.update(clock.seconds(), target, rpm);

                showMissing();
                telemetry.addData("state", fw == null ? "NO FLYWHEEL" : fw.isFaulted() ? "RUN-AWAY GUARD: power cut (no wheel motion at full power). Press B; run Tune 03"
                        : spin ? (feeding ? "SPINNING + FEEDING" : "SPINNING (B = stop)") : "STOPPED (A = spin)");
                telemetry.addData("target / measured (rpm)", "%.0f / %.0f   error %+.0f", target, rpm, spin ? target - rpm : 0);
                telemetry.addData("at target", fw != null && fw.atTarget());
                telemetry.addData("step: time to target", response.reached() ? String.format("%.2f s", response.riseTimeS()) : "not there yet");
                telemetry.addData("overshoot / dip since (rpm)", "%.0f / %.0f", response.overshoot(), response.dip());
                telemetry.addData("battery", vs == null ? "no sensor" : String.format("%.2f V", volts(vs, 0)));
                telemetry.addLine("---- gains (bumpers choose, D-pad left/right change, Y = zero) ----");
                for (int i = 0; i < GAIN.length; i++) {
                    telemetry.addData((i == sel ? ">> " : "   ") + "FlywheelTunables." + GAIN[i], "= %.5f", gain(i));
                }
                telemetry.addLine("Type these into FlywheelTunables to keep them (changes here last until the app restarts).");
                telemetry.update();
            }
        } finally {
            if (fw != null) {
                try { fw.stop(); } catch (RuntimeException ignored) { }
            }
            if (feeder != null) {
                try { feeder.stop(); } catch (RuntimeException ignored) { }
            }
        }
    }

    private static double gain(int i) {
        switch (i) {
            case 0: return FlywheelTunables.kP;
            case 1: return FlywheelTunables.kI;
            case 2: return FlywheelTunables.kD;
            case 3: return FlywheelTunables.kV;
            case 4: return FlywheelTunables.kS;
            default: return FlywheelTunables.kA;
        }
    }

    private static void setGain(int i, double v) {
        switch (i) {
            case 0: FlywheelTunables.kP = v; break;
            case 1: FlywheelTunables.kI = v; break;
            case 2: FlywheelTunables.kD = v; break;
            case 3: FlywheelTunables.kV = v; break;
            case 4: FlywheelTunables.kS = v; break;
            default: FlywheelTunables.kA = v; break;
        }
    }
}
