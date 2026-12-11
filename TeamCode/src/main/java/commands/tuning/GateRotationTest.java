package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import commands.subsystems.gate.GateTunables;
import commands.subsystems.servo.AxonServo;
import commands.subsystems.servo.AxonServoTunables;

/**
 * TUNE 07: gate rotation test. Run Tune 06 first so CLOSED_DEG / OPEN_DEG are right. Only the gate servo is needed.
 * It drives the gate through the same AxonServo the Gate subsystem uses, so slew, feedback and stall detection
 * behave exactly as they do in a match. The gate only ever moves between CLOSED_DEG and OPEN_DEG here.
 *
 * gamepad 1:
 *   A                toggle open / closed
 *   B                start / stop the endurance cycle: open, wait, close, wait, repeat (counts the cycles)
 *   hold X           slow sweep: creeps from closed to open and back at SWEEP_DEG_PER_S, so you can watch for any
 *                    point where the gate binds or rubs
 *   D-pad up / down  cycle period +/- 0.1 s (time spent at each end; starts at 0.6 s)
 *
 * What to check:
 *   - OPEN lets a ball through, CLOSED blocks it, and the gate never pushes hard against a stop (a buzzing servo
 *     means the angle is past the stop: go back to Tune 06).
 *   - If "open" on the screen is the closed position on the robot, swap OPEN_DEG and CLOSED_DEG (or flip
 *     SERVO_REVERSED) in GateTunables.
 *   - With the feedback wire fitted and AxonServoTunables.FEEDBACK_CALIBRATED = true, "measured" follows
 *     "commanded" and STALLED appears if the gate is blocked. Without it the measured angle is just the command.
 *   - Lower the cycle period until the gate no longer reaches both ends: that is how fast the gate really is.
 */
@TeleOp(name = "Tune 07: Gate Rotation Test", group = "Tuning")
public class GateRotationTest extends TuningOpMode {
    private static final double SWEEP_DEG_PER_S = 30;

    @Override
    public void runOpMode() {
        AxonServo servo = null;
        try {
            servo = new AxonServo(hardwareMap, HardwareNames.GATE_SERVO, HardwareNames.GATE_FEEDBACK);
            servo.setReversed(GateTunables.SERVO_REVERSED);
            servo.setTargetDeg(GateTunables.CLOSED_DEG);      // nothing is written until the first update() after PLAY
        } catch (RuntimeException e) {
            note("gate servo \"" + HardwareNames.GATE_SERVO + "\"");
        }

        if (!waitForPlay("Tune 07: the gate goes to CLOSED (" + GateTunables.CLOSED_DEG + " deg) when you press PLAY.",
                "A = toggle, B = start/stop cycling, hold X = slow sweep.")) return;

        Edge a = new Edge(), b = new Edge(), up = new Edge(), down = new Edge();
        boolean open = false, cycling = false;
        int cycles = 0;
        double periodS = 0.6;
        double sweepDeg = GateTunables.CLOSED_DEG;
        int sweepDir = 1;
        ElapsedTime phase = new ElapsedTime(), loop = new ElapsedTime();
        int missedEnds = 0;

        while (opModeIsActive()) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            periodS = TuningMath.adjust(periodS, up.rose(gamepad1.dpad_up), down.rose(gamepad1.dpad_down), 0.1, 0.1, 3.0);
            if (b.rose(gamepad1.b)) {
                cycling = !cycling;
                cycles = 0;
                missedEnds = 0;
                phase.reset();
            }
            if (a.rose(gamepad1.a)) {
                cycling = false;
                open = !open;
            }
            boolean sweeping = gamepad1.x;
            if (sweeping) cycling = false;

            double lo = Math.min(GateTunables.CLOSED_DEG, GateTunables.OPEN_DEG);
            double hi = Math.max(GateTunables.CLOSED_DEG, GateTunables.OPEN_DEG);
            double target;
            if (sweeping) {
                sweepDeg += sweepDir * SWEEP_DEG_PER_S * dt;
                if (sweepDeg >= hi) { sweepDeg = hi; sweepDir = -1; }
                if (sweepDeg <= lo) { sweepDeg = lo; sweepDir = 1; }
                target = sweepDeg;
            } else {
                if (cycling && phase.seconds() >= periodS) {
                    // Count an end as missed if the (trusted) feedback had not arrived when the time ran out.
                    if (servo != null && servo.feedbackTrusted() && !servo.atTarget(GateTunables.AT_TARGET_TOL_DEG)) missedEnds++;
                    open = !open;
                    if (!open) cycles++;
                    phase.reset();
                }
                target = open ? GateTunables.OPEN_DEG : GateTunables.CLOSED_DEG;
                sweepDeg = target;                          // a later sweep starts from where the gate is
                sweepDir = open ? -1 : 1;
            }
            if (servo != null) {
                servo.setTargetDeg(target);
                servo.update();
            }

            showMissing();
            telemetry.addData("mode", sweeping ? "SLOW SWEEP" : cycling ? String.format("CYCLING (%.1f s per end)  B = stop", periodS) : "manual (A toggles)");
            telemetry.addData("gate", sweeping ? "sweeping" : open ? "OPEN" : "CLOSED");
            if (servo != null) {
                telemetry.addData("commanded / measured (deg)", "%.1f / %.1f%s", servo.getTargetDeg(), servo.getPositionDeg(),
                        servo.feedbackTrusted() ? "" : "   (measured = command: feedback not trusted)");
                telemetry.addData("feedback", !servo.hasFeedback() ? "no feedback wire found"
                        : AxonServoTunables.FEEDBACK_CALIBRATED ? String.format("raw %.1f deg, trusted", servo.getRawFeedbackDeg())
                        : String.format("raw %.1f deg (watch it change; set FEEDBACK_CALIBRATED = true once checked)", servo.getRawFeedbackDeg()));
                telemetry.addData("at target", servo.atTarget(GateTunables.AT_TARGET_TOL_DEG));
                telemetry.addData("stalled", servo.isStalled() ? "!! STALLED: the gate is blocked or the angle is past a stop" : "no");
            }
            telemetry.addData("cycles done", cycles);
            if (servo != null && servo.feedbackTrusted()) {
                telemetry.addData("ends not reached in time", "%d%s", missedEnds, missedEnds > 0 ? "   (period too short for this gate)" : "");
            }
            telemetry.addData("positions in use", "CLOSED %.1f, OPEN %.1f deg, reversed %b", GateTunables.CLOSED_DEG, GateTunables.OPEN_DEG, GateTunables.SERVO_REVERSED);
            telemetry.addLine("A toggle | B cycle | hold X slow sweep | D-pad up/down cycle period");
            telemetry.update();
        }
    }
}
