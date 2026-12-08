package commands.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import robot.RobotSettings;

/**
 * Finds the gate servo's range from its zero in 5 degree steps. The servo moves to 0 degrees on INIT.
 * Zero here is servo position 0 (the shortest pulse); degrees assume RobotSettings.AxonServo.TRAVEL_DEG, as Gate does.
 *
 * gamepad 1:
 *   right / left bumper   + / - 5 degrees
 *   X / Y                 save the current angle as MIN / MAX
 * Copy the results into RobotSettings.Gate.CLOSED_DEG / OPEN_DEG.
 */
@TeleOp(name = "Gate Range Finder", group = "Test")
public class GateRangeFinder extends LinearOpMode {
    private static final double STEP_DEG = 5;

    @Override
    public void runOpMode() {
        double travel = RobotSettings.AxonServo.TRAVEL_DEG;
        Servo gate = hardwareMap.tryGet(Servo.class, RobotSettings.Gate.SERVO_NAME);
        if (gate != null) {
            if (gate instanceof PwmControl) {
                ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(
                        RobotSettings.AxonServo.PWM_MIN_US, RobotSettings.AxonServo.PWM_MAX_US));
            }
            gate.setDirection(RobotSettings.Gate.SERVO_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            gate.setPosition(0);
        }
        telemetry.addData("gate", gate == null
                ? "NOT FOUND: " + RobotSettings.Gate.SERVO_NAME
                : "sent to 0 deg (servo position 0). Press START, then use the bumpers.");
        telemetry.update();
        waitForStart();

        double angle = 0;
        Double min = null, max = null;
        boolean lastUp = false, lastDown = false;
        while (opModeIsActive()) {
            if (gamepad1.right_bumper && !lastUp) angle = Math.min(travel, angle + STEP_DEG);
            if (gamepad1.left_bumper && !lastDown) angle = Math.max(0, angle - STEP_DEG);
            lastUp = gamepad1.right_bumper;
            lastDown = gamepad1.left_bumper;
            if (gamepad1.x) min = angle;
            if (gamepad1.y) max = angle;
            if (gate != null) gate.setPosition(angle / travel);

            if (gate == null) telemetry.addData("gate", "NOT FOUND: %s", RobotSettings.Gate.SERVO_NAME);
            telemetry.addLine("RB +5, LB -5, X save MIN, Y save MAX");
            telemetry.addData("angle", "%.0f of %.0f deg (position %.3f)", angle, travel, angle / travel);
            telemetry.addData("MIN", min == null ? "not set" : String.format("%.0f deg", min));
            telemetry.addData("MAX", max == null ? "not set" : String.format("%.0f deg", max));
            telemetry.update();
        }
    }
}
