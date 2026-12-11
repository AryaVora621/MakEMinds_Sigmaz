package commands.tuning;

import robot.HardwareNames;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import commands.subsystems.gate.GateTunables;
import commands.subsystems.servo.AxonServoTunables;

/**
 * TUNE 06: gate zeroing and open / closed positions. Only the gate servo is needed (its analog feedback wire is
 * optional). The servo is driven directly, in the same degrees the Gate subsystem uses
 * (0 .. AxonServoTunables.TRAVEL_DEG, servo position = degrees / TRAVEL_DEG).
 *
 * The servo does NOT move until you press a button, because where it will jump to is unknown until then.
 *
 * gamepad 1:
 *   BACK                 ZERO: send the servo to 0 degrees. Do this with the horn / gate arm OFF, then fit the arm
 *                        in the closed position. After that, 0 degrees is "closed" and the gate cannot be driven
 *                        past its closed stop.
 *   D-pad up / down      jog +/- 1 degree           D-pad right / left   jog +/- 10 degrees
 *   left bumper          remember this angle as CLOSED
 *   right bumper         remember this angle as OPEN
 *   A                    go to the remembered CLOSED angle       B   go to the remembered OPEN angle
 *   Y                    flip the servo direction (a trial). The servo will jump to the mirrored position.
 *   X                    apply CLOSED / OPEN / direction to the running app, so "Tune 07: Gate Rotation Test" uses
 *                        them straight away (lasts until the Robot Controller app restarts)
 *
 * How to use it:
 *   1. Arm off, press BACK, fit the arm closed.   2. Jog until the gate is fully open, press the right bumper.
 *   3. Jog back until it is just closed (not pressing hard on the stop), press the left bumper.
 *   4. Flick between A and B to check both ends, then type the "SET ..." lines into GateTunables.
 * If jogging UP moves the gate toward closed, either swap what you call open/closed or flip the direction (Y).
 */
@TeleOp(name = "Tune 06: Gate Zero + Positions", group = "Tuning")
public class GateZeroTuner extends TuningOpMode {
    @Override
    public void runOpMode() {
        Servo servo = device(Servo.class, HardwareNames.GATE_SERVO, "gate servo");
        AnalogInput feedback = null;
        try {
            feedback = hardwareMap.tryGet(AnalogInput.class, HardwareNames.GATE_FEEDBACK);   // optional: not reported as missing
        } catch (RuntimeException ignored) {
            // no feedback
        }
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(AxonServoTunables.PWM_MIN_US, AxonServoTunables.PWM_MAX_US));
        }
        boolean reversed = GateTunables.SERVO_REVERSED;
        if (servo != null) servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        if (!waitForPlay("Tune 06: gate servo \"" + HardwareNames.GATE_SERVO + "\" " + (servo == null ? "MISSING" : "found")
                        + ", feedback \"" + HardwareNames.GATE_FEEDBACK + "\" " + (feedback == null ? "not found (fine)" : "found") + ".",
                "BACK = zero (arm off!), D-pad jogs, LB/RB remember CLOSED/OPEN, A/B go there.")) return;

        Edge back = new Edge(), up = new Edge(), down = new Edge(), left = new Edge(), right = new Edge(),
                lb = new Edge(), rb = new Edge(), a = new Edge(), b = new Edge(), x = new Edge(), y = new Edge();
        double travel = AxonServoTunables.TRAVEL_DEG;
        double closedDeg = GateTunables.CLOSED_DEG, openDeg = GateTunables.OPEN_DEG;
        double deg = closedDeg;
        boolean commanded = false;       // nothing is written to the servo until the first button
        boolean applied = false;

        while (opModeIsActive()) {
            boolean move = false;
            if (back.rose(gamepad1.back)) { deg = 0; move = true; }
            if (up.rose(gamepad1.dpad_up)) { deg += 1; move = true; }
            if (down.rose(gamepad1.dpad_down)) { deg -= 1; move = true; }
            if (right.rose(gamepad1.dpad_right)) { deg += 10; move = true; }
            if (left.rose(gamepad1.dpad_left)) { deg -= 10; move = true; }
            if (a.rose(gamepad1.a)) { deg = closedDeg; move = true; }
            if (b.rose(gamepad1.b)) { deg = openDeg; move = true; }
            if (y.rose(gamepad1.y)) {
                reversed = !reversed;
                if (servo != null) servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
                applied = false;
                move = move || commanded;   // re-send so the trial direction takes effect (only if already moving)
            }
            deg = TuningMath.clamp(deg, 0, travel);
            // Remember an end only once the servo has really been sent to this angle.
            if (lb.rose(gamepad1.left_bumper) && commanded) { closedDeg = deg; applied = false; }
            if (rb.rose(gamepad1.right_bumper) && commanded) { openDeg = deg; applied = false; }
            if (x.rose(gamepad1.x)) {
                GateTunables.CLOSED_DEG = closedDeg;
                GateTunables.OPEN_DEG = openDeg;
                GateTunables.SERVO_REVERSED = reversed;
                applied = true;
            }
            if (move && servo != null) {
                servo.setPosition(travel > 0 ? deg / travel : 0);
                commanded = true;
            }

            showMissing();
            telemetry.addData("servo", !commanded ? "NOT MOVED YET (press BACK to zero, or jog)"
                    : String.format("%.1f deg  (position %.3f)%s", deg, travel > 0 ? deg / travel : 0, reversed ? "  direction REVERSED" : ""));
            if (feedback != null) {
                double v = feedback.getVoltage();
                double span = AxonServoTunables.FEEDBACK_V_MAX - AxonServoTunables.FEEDBACK_V_MIN;
                double fdeg = span > 0 ? (v - AxonServoTunables.FEEDBACK_V_MIN) / span * AxonServoTunables.FEEDBACK_FULL_SCALE_DEG : 0;
                telemetry.addData("feedback", "%.3f V = %.1f deg raw (uncalibrated; it should change when the gate moves)", v, fdeg);
            } else {
                telemetry.addData("feedback", "none (the gate then trusts the commanded angle)");
            }
            telemetry.addData("remembered CLOSED / OPEN", "%.1f / %.1f deg   (travel between them %.1f deg)", closedDeg, openDeg, Math.abs(openDeg - closedDeg));
            telemetry.addLine("---- type these into GateTunables ----");
            telemetry.addData("SET GateTunables.CLOSED_DEG", "= %.1f%s", closedDeg, closedDeg != GateTunables.CLOSED_DEG ? "   (CHANGED)" : "");
            telemetry.addData("SET GateTunables.OPEN_DEG", "= %.1f%s", openDeg, openDeg != GateTunables.OPEN_DEG ? "   (CHANGED)" : "");
            telemetry.addData("SET GateTunables.SERVO_REVERSED", "= %b%s", reversed, reversed != GateTunables.SERVO_REVERSED ? "   (CHANGED)" : "");
            telemetry.addLine(applied ? "Applied live: Tune 07 will use these until the app restarts."
                    : "X = apply live for Tune 07 (does not save: still type them in).");
            telemetry.addLine("BACK zero | D-pad jog 1 / 10 deg | LB = CLOSED here, RB = OPEN here | A / B go there | Y flip");
            telemetry.update();
        }
        // The servo keeps holding its last position: nothing to stop.
    }
}
